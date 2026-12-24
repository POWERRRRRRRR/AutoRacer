"""Reprojection, occlusion and source isolation checks for the offline TM99 fit."""
import sys
import unittest


def setUpModule():
    global np, far
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove,path)
    import numpy as np
    from simulation.carmaker import pix_fit_strata_far as far


class Directional(unittest.TestCase):
    def test_excludes_nonproduction_views(self):
        frames = np.concatenate([np.arange(i,i+25) for i in (949,2786,3473,4625)])
        train = frames[np.arange(100)%25%3!=0]
        np.testing.assert_array_equal(far._clip_ids(frames,train),train)
        with self.assertRaises(ValueError):
            far._clip_ids(frames,train[::-1])
        with self.assertRaises(ValueError):
            far._clip_ids(frames+1,train+1)

    def test_occlusion_is_frontmost_optical_axis_distance(self):
        lens = (1.,1.,.5,.5)
        rays = far._rays((3,5),lens)
        p = np.vstack([rays[2,4]*8.,rays[2,4]*3.,-rays[0,1],rays[0,2]*5.])
        depth = far._zbuffer(p,np.zeros(3),np.eye(3),(3,5),lens)
        self.assertEqual(depth[2,4],3.)
        self.assertEqual(depth[0,2],5.)
        self.assertTrue(np.isinf(depth[0,1]))
        self.assertEqual(np.isfinite(depth).sum(),2)

    def test_no_false_surface_at_image_border(self):
        z = np.full((50,52),np.inf,'f')
        z[24,23] = 67.
        image = np.zeros_like(z)
        image[:,29:] = 90.
        d,c = far._support(z,image,12,2)
        self.assertTrue((d[[0,-1]]==0).all())
        self.assertTrue((d[:,[0,-1]]==0).all())
        self.assertTrue((c[d==0]==0).all())
        self.assertTrue((d[:,29:]==0).all())
        self.assertEqual(d[24,27],67.)

    def test_depth_slack_protects_foreground(self):
        def sample(vals):
            a = np.array(vals,'f')
            return a,(a>0).astype('f')
        z,l,_ = far._merge(sample([3.,80.,90.,0.,0.]),sample([5.,67.,0.,0.,0.]),
                           sample([32.,66.,49.,57.,0.]))
        np.testing.assert_array_equal(l,[1,2,3,3,0])
        np.testing.assert_array_equal(z,[3.,67.,49.,57.,0.])

    def test_shell_coordinates_remain_fixed_across_translations(self):
        r = 900.
        p = np.array([360.,0.,np.sqrt(r*r-360**2)])
        for e in (np.zeros(3),np.array([6.,1.,3.])):
            d = (p-e)/(p-e)[2]
            z = far._sphere(d,e,r)
            np.testing.assert_allclose(d*z+e,p,atol=1e-6)
        with self.assertRaises(ValueError):
            far._sphere(d,np.array([r,0.,0.]),r)

    def test_sky_never_overwrites_geometry(self):
        shape = (30,40)
        rays = far._rays(shape,(66.,66.,20.,15.))
        image = np.full(shape+(3,),240,'u1')
        z = np.zeros(shape,'f')
        l = np.zeros(shape,'u1')
        confidence = np.zeros_like(l)
        z[:,16:19] = 9.
        l[:,16:19] = 2
        confidence[:,16:19] = 199
        angular = np.full(shape,np.inf,'f')
        angular[15,26] = 1.
        far._background(z,l,confidence,image,angular,rays,np.zeros(3),np.eye(3),np.zeros(3))
        self.assertGreater((l==4).sum(),150)
        self.assertTrue((l[:,16:19]==2).all())
        self.assertTrue((confidence[:,16:19]==199).all())
        self.assertTrue((z[:,16:19]==9).all())
        np.testing.assert_array_equal(np.isinf(z),l==4)

    def test_world_sky_does_not_wrap_for_charts_wider_than_half_sphere(self):
        axes = (2.91,.45,640.,(560,2280))
        origin = np.array([780.,-1250.,420.],'f')
        verts,faces = far._dome_mesh(origin,axes)
        self.assertEqual(verts.dtype,np.float32)
        self.assertEqual(faces.dtype,np.uint32)
        expected = verts[:,3:]*np.array(axes[-1][::-1])-.5
        actual = far._dome_lookup(verts[:,:3]-origin,axes)
        np.testing.assert_allclose(actual,expected,rtol=0.,atol=.002)
        self.assertEqual(faces.max(),len(verts)-1)
        p = verts[faces,:3]-origin
        facing = (np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])*p[:,0]).sum(1)
        self.assertTrue((facing<0).all())

    def test_blank_angular_coverage_prohibits_sky_colour(self):
        pose = np.array([[0.,-1.,0.],[0.,0.,-1.],[1.,0.,0.]])[None]
        axes = far._dome_axes(pose)
        image = np.full((1,600,960,3),244,'u1')
        measured = np.full((1,600,960),far.LANDMARK,'u1')
        with self.assertRaises(ValueError):
            far._dome_texture(pose,image,measured,axes)
