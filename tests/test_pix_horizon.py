"""TM99 horizon geometry, observation provenance and visibility tests (CPU only)."""
import gzip
from pathlib import Path
import sys
import tempfile
import unittest


def setUpModule():
    global h, np
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_horizon as h


class HorizonTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.pose = np.r_[np.zeros(3), np.eye(3).ravel(), 240., 256.5, 192.5, 0., 0.]
        self.rays = np.zeros((2, 12), 'f')
        self.rays[1, 0] = 2.
        self.rays[1, 8] = 1.
        self.rays[1, 10] = 2.
        self.rays.view('u1')[:, 36:40] = [100, 100, 100, 5]
        v = [0., 0., 100.]-self.rays[:, :3]
        self.rays[:, 3] = 1./np.linalg.norm(v, axis=1)
        self.rays[:, 4:7] = v*self.rays[:, 3:4]
        self.depth = np.full((192, 256), 1.e5, 'f')

    def test_two_baselines_supported_single_view_and_conflicts_rejected(self):
        def eligible(rays, axis=np.zeros((1, 3))):
            return h._corroborate(rays, [0], axis).tolist()
        self.assertEqual(eligible(self.rays), [0])
        self.assertFalse(eligible(self.rays[:1]))
        self.assertFalse(eligible(self.rays, np.array([[0., 0., 98.]])))
        for col, val in [(10, .3), (8, 0), (3, .007)]:
            other = self.rays.copy()
            other[1, col] = val
            self.assertFalse(eligible(other))
        aligned = self.rays.copy()
        aligned[1, :3] = [0., 0., 2.]
        aligned[1, 4:7] = [0., 0., 1.]
        self.assertFalse(eligible(aligned))
        mismatch = self.rays.copy()
        mismatch.view('u1')[1, 36:39] = 240
        self.assertFalse(eligible(mismatch))

    def test_tangent_plane_and_visibility(self):
        raw = np.full((768, 1024), 100, 'u1')
        hd = np.full((840, 1152, 3), 100, 'u1')
        for sample, frame, count in [(h._samples, hd, 25), (h._raw_samples, raw, 16)]:
            def generate():
                return sample(self.rays[:1], self.pose, frame, self.depth, 1.)
            self.depth.fill(1.e5)
            x = generate()
            self.assertEqual(len(x), count)
            self.assertEqual(len(np.unique(x[:, :3], axis=0)), count)
            np.testing.assert_allclose(x[:, 2], 100., atol=.0001)
            np.testing.assert_allclose(x[:, 3:6]*255, 100., atol=.001)
            self.assertEqual(len(h.fit.pack_mip(x)), count)
            self.depth[96, 128] = 8.
            self.assertEqual(len(generate()), 0)
            self.depth.fill(1.e5)
            frame.fill(200)
            self.assertEqual(len(generate()), 0)

    def test_measured_subpixel_contrast_and_misregistration(self):
        gray = np.full((768, 1024), 100, 'u1')
        gray[384:388, 512:514] = 75
        gray[384:388, 514:516] = 125
        x = h._raw_samples(self.rays[:1], self.pose, gray, self.depth, 1.)
        self.assertEqual(len(x), 16)
        np.testing.assert_allclose(x[x[:, 0] < 0, 3:6]*255, 75., atol=.005)
        np.testing.assert_allclose(x[x[:, 0] > 0, 3:6]*255, 125., atol=.005)
        self.pose[13] += .25
        with self.assertRaisesRegex(ValueError, 'calibrated'):
            h._raw_samples(self.rays[:1], self.pose, gray, self.depth, 1.)

    def test_exclusions_bad_pose_and_existing_scene(self):
        atlas = self.root/'atlas.npz'
        np.savez(atlas, row=np.array([[1, 0, 0, 0, 0, 34]]), poses=self.pose[None], axis=np.zeros((1, 3)))
        h._survey(atlas, [[1, 35]])
        with self.assertRaisesRegex(ValueError, 'evaluation'):
            h._survey(atlas, [[1, 34]])
        sample = self.root/'camera.npz'
        np.savez(sample, idx=[0], cameras=np.zeros((1, 40)))
        with self.assertRaisesRegex(ValueError, 'misalignment'):
            h._camera_rows(sample, self.pose[None])
        with self.assertRaisesRegex(ValueError, 'fresh overlay'):
            h.course_horizon(None, None, None, None, None, None, [], self.root)

    def test_occlusion_depth_delta_and_corrupt_plane(self):
        path = self.root/'depth'
        a = np.zeros((96, 128), 'u2')
        a[40, 70] = 258
        delta = np.diff(a.astype(int), axis=1, prepend=0).astype('<u2')
        path.write_bytes(gzip.compress(delta.reshape(-1, 1).view('u1').T.tobytes()))
        d = h._occlusion(path)
        self.assertAlmostEqual(float(d[40, 70]), .4*np.e, places=5)
        self.assertEqual(d[41, 71], d[40, 70])
        self.assertGreater(d[40, 72], 500)
        path.write_bytes(gzip.compress(b'bad'))
        with self.assertRaisesRegex(ValueError, 'plane'):
            h._occlusion(path)

    def test_illumination_excludes_depth_and_neutral_ground(self):
        image = np.full((384,512,3),246,'u1')
        rays,colours = h._sky_pixels(image,self.pose,self.depth)
        self.assertGreater(len(rays),1000)
        self.assertTrue(np.all(colours==246))
        blocked = np.ones((96,128),'f')*30
        self.assertEqual(len(h._sky_pixels(image,self.pose,blocked)[0]),0)
        tilted = self.pose.copy()
        tilted[3:12] = np.diag([1.,-1.,-1.]).ravel()
        self.assertEqual(len(h._sky_pixels(image,tilted,self.depth)[0]),0)
        with self.assertRaises(ValueError):
            h._sky_pixels(image,self.pose,np.ones((96,127)))

    def test_finite_micromesh_uses_real_detector_and_does_not_bridge_holes(self):
        from numpy.testing import assert_allclose
        pose = self.pose.copy()
        q = np.tile(self.rays[0],(2,1))
        q[:,3] = [.02,.01]
        gray = np.full((768,1024),100,'u1')
        gray[385,513] = 116
        pts,colour,_ = h._terrain_patches(q,pose,gray,self.depth,1.)
        point,faces,atlas = h._pack_patches(pts,colour)
        self.assertTrue(np.all(np.ptp(point[faces,2],axis=1)==0.))
        self.assertTrue(np.all(np.cross(pts[:,1]-pts[:,0],pts[:,2]-pts[:,0])[:,2]<0.))
        assert_allclose(np.unique(point[:,2]),[50.,100.])
        self.assertGreater(atlas[2,2,0],atlas[2,3,0])
        self.assertTrue((atlas[:,5:7,3]==0).all())
        self.assertEqual(len(h._terrain_patches(q,pose,gray,self.depth*.0002,1.)[0]),0)
        self.assertEqual(len(h._terrain_patches(q,pose,gray,self.depth,1.7)[0]),0)

    def test_unmeasured_shape_requires_directional_consensus_across_centres(self):
        a,b = np.meshgrid(np.linspace(3.,3.28,72),np.linspace(.12,.19,28))
        rays = np.stack((np.cos(a)*np.cos(b),np.sin(a)*np.cos(b),np.sin(b)),2).reshape(-1,3)
        doubled = np.tile(rays,(2,1))
        offset = np.repeat([-7.,7.],len(rays))
        c = np.full((len(doubled),3),120,'u1')
        origin = np.array([80.,3.,120.])
        self.assertIsNone(h._direction_chart(origin,doubled,c,offset*0.,sky=False))
        page = h._direction_chart(origin,doubled,c,offset,sky=False)
        self.assertIsNotNone(page)
        p,_,rgba = page
        self.assertGreater(rgba[:,0,3].max(),30)
        self.assertGreater(rgba[:,-1,3].max(),30)
        self.assertEqual(rgba[:,400:750,3].max(),0)
        source = np.linalg.norm(p[:,:3]-origin,axis=1)
        np.testing.assert_allclose(source,900.,atol=.001)
        c[:len(rays)] = 15
        self.assertIsNone(h._direction_chart(origin,doubled,c,offset,sky=False))

    def test_dense_single_detector_cannot_count_as_multiple_views(self):
        empty = self.rays[:0]
        first = np.repeat(self.rays[:1], 30, axis=0)
        self.assertFalse(len(h._independent_matches(first, empty)))
        # 30 observations nearby from the source are not allowed to crowd
        # the only independent match out of the neighbourhood.
        rays = np.vstack((first, self.rays[1]))
        self.assertEqual(len(h._independent_matches(rays, empty)), len(rays))
        rays[-1, 8] = rays[0, 8]
        self.assertFalse(len(h._independent_matches(rays, empty)))

    def test_ridge_texels_and_metric_corners_are_shared_only_at_consistent_depth(self):
        gray = np.full((768,1024),100,'u1')
        rays = np.tile(self.rays[0],(2,1))
        delta = np.array([2./self.pose[12],0.,1.])
        rays[1,4:7] = delta/np.linalg.norm(delta)
        def emit():
            xyz,col,_,cell,cam,inv = h._ridge_cells(rays,self.pose,gray,self.depth,1.)
            return h._pack_ridge(xyz,col,cell,cam,inv)
        v,f,img = emit()
        self.assertEqual(len(v),6)
        self.assertEqual(len(f),4)
        self.assertEqual(len(set(f[:2].ravel())&set(f[2:].ravel())),2)
        self.assertTrue((img[3:5,5:7,3]==200).all())
        self.assertTrue((img[3:5,5:7,0]==100).all())
        rays[1,3] = .02
        v,f,img = emit()
        self.assertEqual(len(v),8)
        self.assertFalse(set(f[:2].ravel())&set(f[2:].ravel()))
        self.assertTrue((img[3:5,5:7,3]<100).all())
        self.depth[96,129] = 2.
        v,f,img = emit()
        self.assertEqual(len(v),4)
        self.assertFalse(img[:,6:,3].any())
        self.depth.fill(1.e5)
        rays[1] = rays[0]
        with self.assertRaisesRegex(ValueError,'repeated detector'):
            emit()

    def test_horizon_refuses_to_replace_an_existing_world(self):
        with self.assertRaisesRegex(ValueError,'fresh overlay'):
            h.course_layers(None,None,None,None,None,None,None,self.root)
