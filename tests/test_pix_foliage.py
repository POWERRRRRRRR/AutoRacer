"""World-space TM99 appearance fitting, independent of CarMaker and B1."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest


def setUpModule():
    global np, foliage
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_foliage as foliage


class SharedAppearanceTests(unittest.TestCase):
    def setUp(self):
        self.raw = np.arange(32,dtype='u1').reshape(1,32)
        self.raw[:,15] = 180
        self.raw[:,20:23] = 84
        self.raw[:,23:] = 124
        # Four equally weighted observations at two different bearings.
        self.m = np.array([[4,4,4,4*118**2,472,472,472,3.2,0,0]],'f')

    def test_consensus_improves_color_without_moving_geometry(self):
        out = foliage.reconcile(self.raw,self.m)
        np.testing.assert_array_equal(out[:,:20],self.raw[:,:20])
        self.assertTrue((out[:,20:23]>84).all())
        self.assertTrue((out[:,20:23]<118).all())
        self.assertTrue((out[:,23:]>124).all())
        view = np.array([[.8,-.6,0]],'f')
        before = foliage._shade(self.raw,view)
        after = foliage._shade(out,view)
        self.assertLess(abs(after-118).mean(),abs(before-118).mean())

    def test_single_image_repeated_bearing_and_disagreement_are_rejected(self):
        for col,value in [(0,0),(0,1),(7,4),(3,4*(118**2+51**2)),(2,12)]:
            m = self.m.copy()
            m[0,col] = value
            np.testing.assert_array_equal(foliage.reconcile(self.raw,m),self.raw)
        for m in (self.m[:,:9],self.m*np.nan,-self.m):
            with self.assertRaises(ValueError):
                foliage.reconcile(self.raw,m)

    def test_saturated_unsupported_lobe_fades_without_copying_foreground(self):
        self.raw[:,20:] = 255
        out = foliage.reconcile(self.raw,self.m)
        self.assertTrue(0<out[0,15]<self.raw[0,15])
        np.testing.assert_array_equal(out[:,:15],self.raw[:,:15])
        np.testing.assert_array_equal(out[:,16:],self.raw[:,16:])
        self.raw[:,23:] = 128
        np.testing.assert_array_equal(foliage.reconcile(self.raw,self.m),self.raw)

    def test_depth_discontinuity_and_points_behind_camera(self):
        camera = np.r_[np.zeros(3),np.eye(3).ravel(),240.,256.,192.,0.,0.].astype('f')
        xyz = np.array([[0,0,4],[0,0,9],[0,0,-2]],'f')
        catalog = xyz,np.arange(3),np.arange(4),xyz
        image = np.full((384,512,3),120,'u1')
        ids,direction,rgb,d = foliage._project(camera,catalog,image)
        np.testing.assert_array_equal(ids,[0])
        np.testing.assert_array_equal(d,[4])
        np.testing.assert_array_equal(direction,[[0,0,1]])
        np.testing.assert_array_equal(rgb,[[120,120,120]])

    def test_reserved_photo_rejected_before_pixel_access(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)
            np.savez(p/'atlas.npz',row=[[0,1,0,0,0,111]],poses=[[0]],names=['missing.npy'])
            np.save(p/'ex.npy',[[0,111]])
            np.save(p/'s.npy',[10.])
            with self.assertRaisesRegex(ValueError,'reserved'):
                foliage._training(p,p/'ex.npy',p/'s.npy')

    def test_heldout_pixels_do_not_contribute_to_fit(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)
            np.savez(p/'source.npz',ids=[1,2],check=[False,True])
            np.save(p/'shared.npy',np.zeros((1,32),'u1'))
            (p/'measurements').mkdir()
            (p/'measured.json').write_text('{"count":2}')
            for other in (12,240):
                np.savez(p/'measurements'/'00000.npz',i=[0,0],rgb=[[99]*3,[other]*3],
                         cam=[1,2],d=[[127,0,0]]*2,r=[40,40])
                foliage.aggregate(p)
                m = np.load(p/'moments.npy')
                self.assertEqual(m[0,0],1)
                self.assertAlmostEqual(m[0,4]/m[0,1],99,places=4)


class CrownGeometryTests(unittest.TestCase):
    def test_lateral_frame_and_two_visit_agreement(self):
        axis=np.zeros((2,10))
        axis[1,0:2]=10
        axis[:,4]=1
        axis[:,8:]=3.
        hits=np.array([[[4.,-6.,2.5,2.,3.],[4.2,-6.,2.5,1.,4.]]],'f')
        xyz,_,_,_,keep=foliage._crown_grid(hits,axis)
        np.testing.assert_allclose(xyz,[[4.1,-6.,2.5]])
        self.assertTrue(keep[0])
        hits[0,0,1]+=1
        self.assertFalse(foliage._crown_grid(hits,axis)[-1][0])
        hits[0,1,3]=0
        with self.assertRaises(ValueError):
            foliage._crown_grid(hits,axis)

    def test_overlapping_canopies_stay_separate(self):
        xyz=np.array([[x,y,z] for x in (.2,.6) for y in (4.2,7.4)
                      for z in (2.2,2.6)],'f')
        faces=foliage._branch_faces(xyz,xyz)
        self.assertEqual(len(faces),4)
        self.assertFalse(np.ptp(xyz[faces,1],axis=1).any())
        xyz[xyz[:,0]>.5,0]+=1
        self.assertFalse(len(foliage._branch_faces(xyz,xyz)))

    def test_motion_and_colour_support_are_both_required(self):
        poses=np.zeros((2,17),'f')
        observations=np.array([[0,i,20,40,50,90,45,.8,5.] for i in range(2)],'f')
        self.assertFalse(len(foliage._confirmed(observations,poses)))
        poses[1,0]=1.
        self.assertEqual(len(foliage._confirmed(observations,poses)),2)
        observations[1,4:7]=[155.,199.,154.]
        self.assertFalse(len(foliage._confirmed(observations,poses)))

    def test_opaque_occluder_and_holes_are_not_painted_over(self):
        eye=np.r_[np.zeros(3),np.eye(3).ravel(),240.,256.,192.,0.,0.].astype('f')
        xyz=np.array([[0,0,4],[0,0,8],[0,0,-3]],'f')
        image=np.full((384,512,3),[50,84,43],'u1')
        obs=foliage._crown_observations(eye,xyz,np.ones(3,bool),image)
        np.testing.assert_array_equal(obs[0],[0])
        rows=np.zeros((1,2),'i')
        image[:,264:274]=[168,201,245]
        scatter=dict(error=np.full(3,.07),votes=np.full(3,5),xyz=xyz)
        uv=np.array([[[240.,175.],[288.,175.],[240.,230.]]],'f')
        (v,faces,rgba),_=foliage._patches(np.array([[0,1,2]]),np.array([0]),
                uv,np.ones(1),(rows,None,[image[None]],None,np.ones(1)),scatter)
        self.assertTrue(rgba[4,4,3]>0)
        self.assertEqual(rgba[4,8,3],0)
        self.assertTrue(rgba[...,3].max()<255)
        np.testing.assert_array_equal(v[:,:3],xyz)
        np.testing.assert_array_equal(faces,[[0,1,2]])

    def test_reservation_precedes_image_access(self):
        with TemporaryDirectory() as tmp:
            p=Path(tmp)
            np.savez(p/'atlas.npz',row=[[1,0,0,0,0,42]],poses=np.zeros((1,17)),names=['absent'])
            np.save(p/'excluded.npy',[[1,42]])
            np.save(p/'gain.npy',[1.])
            np.save(p/'s.npy',[3.])
            with self.assertRaisesRegex(ValueError,'reserved'):
                foliage._crown_inputs(p,p/'s.npy',p/'excluded.npy',p/'gain.npy')


if __name__ == '__main__':
    unittest.main()
