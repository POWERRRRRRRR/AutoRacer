"""SyncFix guidance contracts. No GPU, model download or TM99 assets."""
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


def setUpModule():
    global np, sync
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_syncfix as sync


class SyncFixGuidance(unittest.TestCase):
    def setUp(self):
        self.poses = (np.array([949,2786,3473,4625])[:,None]+np.arange(25)).ravel()
        self.train, self.hold = sync.distill.portions(self.poses)

    def test_window_coverage_without_holdout_or_cut(self):
        output = []
        for group, take in sync._windows():
            views = self.train[list(group)]
            self.assertFalse(set(views)&set(self.hold))
            self.assertEqual(len(set(views//25)), 1)
            self.assertEqual(len(set(group)), 3)
            self.assertIn(1,take)
            output.extend(group[k] for k in take)
        self.assertEqual(output,list(range(64)))

    def test_held_pixels_never_read_and_mismatches_rejected(self):
        class Renders:
            dtype = np.uint8
            shape = (100,600,960,3)
            seen = []
            def __getitem__(self, ids):
                self.seen.extend(ids.tolist())
                return ids.copy()
        renders = Renders()
        invalid = self.train.copy()
        invalid[0] = 0
        for bad in (invalid, self.train[::-1], self.train[:-1], self.train.astype('f')):
            with self.assertRaises(ValueError):
                sync._select(self.poses, bad, renders)
        with self.assertRaises(ValueError):
            sync._select(self.poses+1, self.train, renders)
        self.assertEqual(renders.seen, [])
        with patch.object(sync,'TRAIN_RGB',hashlib.sha256(self.train).hexdigest()):
            rows = sync._select(self.poses,self.train,renders)
            np.testing.assert_array_equal(rows,self.train)
        self.assertEqual(renders.seen,self.train.tolist())
        with self.assertRaisesRegex(ValueError,'frozen'):
            sync._select(self.poses,self.train,renders)

    def test_no_reference_or_resampling(self):
        rgb = np.random.default_rng(243).integers(0,256,(3,600,960,3),dtype=np.uint8)
        def identity(images, **kwargs):
            self.assertEqual(kwargs,dict(num_reference_samples=0,num_sampling_steps=1,
                                         resize_hw=(608,960)))
            self.assertEqual(len(images),3)
            self.assertEqual(images[0].size,(960,608))
            for i,pic in enumerate(images):
                np.testing.assert_array_equal(np.asarray(pic)[3],rgb[i,1])
            return images
        np.testing.assert_array_equal(sync._predict(rgb,identity),rgb)
        with self.assertRaises(ValueError):
            sync._predict(rgb[:2],identity)
        with self.assertRaises(ValueError):
            sync._predict(rgb,lambda x,**kwargs:x[:1])

    def test_detects_missing_multiview_or_unseeded_result(self):
        rgb = np.arange(3,dtype='u1')[:,None,None,None]
        def joint(x):
            return x+x[:1]
        self.assertEqual(sync._control(rgb,joint(rgb),joint),1.)
        with self.assertRaisesRegex(ValueError,'cross-view'):
            sync._control(rgb,rgb,lambda x:x)
        with self.assertRaisesRegex(ValueError,'repeatable'):
            sync._control(rgb,rgb,lambda x:x+1)

    def test_modified_code_weights_or_configs_are_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root/'revision').write_text(sync.REVISION)
            pkg = root/'src/src/syncfix'
            pkg.mkdir(parents=True)
            mod = pkg/'model.py'
            mod.write_bytes(b'example')
            code = hashlib.sha256(b'model.py\0example').hexdigest()
            frozen = {}
            for key in sync.ASSETS:
                path = root/key
                path.parent.mkdir(parents=True,exist_ok=True)
                path.write_bytes(key.encode())
                frozen[key] = hashlib.sha256(key.encode()).hexdigest()
            with patch.object(sync,'CODE',code),patch.object(sync,'ASSETS',frozen):
                sync._verify(root)
                for key in frozen:
                    (root/key).write_bytes(b'changed')
                    with self.assertRaisesRegex(ValueError,'asset'):
                        sync._verify(root)
                    (root/key).write_bytes(key.encode())
                mod.write_bytes(b'changed')
                with self.assertRaisesRegex(ValueError,'package'):
                    sync._verify(root)

    def test_native_windows_share_codes_only_inside_the_split(self):
        groups = [[] for _ in self.train]
        for views, _ in sync._windows():
            for row in views:
                groups[row].append(views)
        for clip in range(4):
            counts = [len(w) for w in groups[16*clip:16*(clip+1)]]
            self.assertEqual(counts,[1,2]+[3]*12+[2,1])
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            np.save(p/'frames.npy',self.poses)
            np.save(p/'train.npy',self.hold)
            # Missing RGB proves validation happens before opening any pixels.
            with self.assertRaisesRegex(ValueError,'poses'):
                sync._native_input(p,p/'absent.npy','')
            np.save(p/'train.npy',self.train)
            np.save(p/'partial.npy',np.empty((63,1,1,3),'u1'))
            with self.assertRaisesRegex(ValueError,'RGB'):
                sync._native_input(p,p/'partial.npy','')

    def test_native_input_digest_and_exact_order(self):
        renders = np.broadcast_to(np.uint8(0),(64,1200,1920,3))
        seq = [self.poses, self.train, renders]*2
        with patch.object(sync.np,'load',side_effect=seq), \
             patch.object(sync.harmonizer,'digest',return_value='known'):
            p = Path('test')
            f,t,x = sync._native_input(p,p,'known')
            self.assertIs(x,renders)
            np.testing.assert_array_equal(f,self.poses[self.train])
            np.testing.assert_array_equal(t,self.train)
            with self.assertRaisesRegex(ValueError,'digest'):
                sync._native_input(p,p,'forged')

    def test_native_consensus_bounds_outliers_without_changing_the_camera(self):
        anchor = np.random.default_rng(13).normal(size=(4,3,7)).astype('f')
        fused,spread = sync._consensus([anchor])
        np.testing.assert_array_equal(fused,anchor)
        self.assertFalse(spread.any())
        outlier = anchor.copy()
        outlier[:,2,:] += 20.
        fused,spread = sync._consensus([anchor,outlier,anchor])
        np.testing.assert_allclose(fused,anchor,atol=.02)
        self.assertTrue((spread[2]>1.).all())
        self.assertTrue((spread[:2]<1.e-6).all())
        np.testing.assert_allclose(sync._consensus([outlier,anchor,anchor])[0],
                                   fused,atol=1.e-6)
        for bad in ([],[anchor]*4,[anchor*np.nan],[anchor[0]]):
            with self.assertRaises(ValueError):
                sync._consensus(bad)

    def test_native_flow_step_groups_all_three_views_and_rejects_conditioning(self):
        from unittest.mock import Mock
        model = Mock()
        model._get_conditioning.return_value = dict(cond={})
        model.sampling_noise_scheduler.timesteps = [Mock()]
        model.sampling_noise_scheduler.step.return_value = ('result',)
        x = Mock()
        self.assertEqual(sync._native_latent(model,x),'result')
        self.assertEqual(model.denoiser.call_args.kwargs['num_views'],3)
        self.assertIs(model.denoiser.call_args.kwargs['sample'],x)
        self.assertEqual(model.sampling_noise_scheduler.step.call_count,1)
        model._get_conditioning.return_value = dict(cond={'reference':'image'})
        with self.assertRaisesRegex(ValueError,'unconditioned'):
            sync._native_latent(model,x)
        self.assertEqual(model.denoiser.call_count,1)


if __name__=='__main__':
    unittest.main()
