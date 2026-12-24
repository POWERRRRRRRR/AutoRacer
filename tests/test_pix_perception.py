"""Matched-camera appearance regression. No live sensors or external images needed."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest


def setUpModule():
    global cv, np, perception, perception_checks
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import cv2 as cv
    import numpy as np
    from simulation.carmaker.pix_fit_detail import perception, perception_checks
    unittest.addModuleCleanup(cv.setNumThreads, cv.getNumThreads())
    cv.setNumThreads(1)


class PairedImages(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rng = np.random.default_rng(297)
        cls.real = np.full((2, 192, 320, 3), 80, np.uint8)
        for x in cls.real:
            for i in range(110):
                p = tuple(rng.integers([5, 5], [315, 186]))
                cv.circle(x, p, int(rng.integers(2, 9)), (20, 190, 240), -1, cv.LINE_AA)
        cls.clean = perception(cls.real, cls.real)

    def test_improvement_requires_recovery_of_real_detail(self):
        blurred = np.stack([cv.GaussianBlur(x, (0, 0), 2.0) for x in self.real])
        before = perception(self.real, blurred)
        self.assertTrue(all(perception_checks(before, self.clean).values()))
        self.assertFalse(all(perception_checks(self.clean, self.clean).values()))
        self.assertEqual(perception(self.real, self.real, workers=2), self.clean)
        self.assertEqual(self.clean['mean']['registered'], 1.)
        self.assertEqual(self.clean['mean']['gradient_fidelity'], 1.)
        self.assertEqual(self.clean['mean']['edge_f1'], 1.)

    def test_shifted_edges_have_descriptors_but_wrong_geometry(self):
        wrong = perception(self.real, np.roll(self.real, 9, axis=2))
        for row in wrong['rows']:
            self.assertGreater(row['matches'], 30)
            self.assertLess(row['correct'], 8)
            self.assertAlmostEqual(row['max_corner_px320'], 9., delta=.3)
            self.assertFalse(row['registered'])
        self.assertFalse(perception_checks(self.clean, wrong)['registration'])

    def test_new_lines_noise_and_sharpening_do_not_count_as_real_structure(self):
        extra = self.real.copy()
        for x in extra:
            cv.line(x, (150, 100), (55, 191), (255, 255, 255), 4, cv.LINE_AA)
        noise = np.random.default_rng(11).normal(0, 25, extra.shape)
        noisy = np.clip(self.real+noise, 0, 255).astype(np.uint8)
        sharp = np.stack([cv.addWeighted(x, 4, cv.GaussianBlur(x, (0, 0), 1.4), -3, 0)
                          for x in self.real])
        for name, image, guard in [('line', extra, 'false_edges'), ('noise', noisy, 'false_edges'),
                                   ('overshoot', sharp, 'gradient')]:
            with self.subTest(name):
                scores = perception(self.real, image)
                self.assertFalse(perception_checks(self.clean, scores)[guard])

    def test_empty_scene_is_a_failed_pair_not_a_missing_sample(self):
        x = self.real.copy()
        x[1] = 0
        report = perception(x, x)
        self.assertEqual(report['mean']['registered'], .5)
        self.assertEqual(report['rows'][1]['edge_f1'], 0.)
        self.assertIsNone(report['rows'][1]['max_corner_px320'])
        json.dumps(report, allow_nan=False)

    def test_contract_and_reference_order(self):
        x = self.real
        for wrong in (x[:1], x[..., 0], x.astype('f'), x[:0]):
            with self.assertRaises(ValueError):
                perception(x, wrong)
        with self.assertRaises(ValueError):
            perception_checks(self.clean, perception(x[::-1], x[::-1]))
        with self.assertRaises(ValueError):
            perception(x[:0], x[:0])


class BlindGallery(unittest.TestCase):
    def test_motion_requires_the_same_camera_and_complete_packet(self):
        from simulation.carmaker.pix_fit_detail import _gallery_packet
        ref = dict(eye=np.eye(3), rot=np.repeat(np.eye(3)[None], 3, 0), s=np.array([10., 11., 12.]))
        packet = dict(rgb=np.arange(12, dtype=np.uint8), lengths=np.array([2, 6, 4]),
                      frame=np.arange(3), **ref)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'00000.npz'
            np.savez(path, **packet)
            rows = _gallery_packet(path, ref, 0, measured=True)
            self.assertEqual([len(a) for a in rows], [2, 6, 4])
            np.testing.assert_array_equal(np.concatenate(rows), packet['rgb'])
            for change in [dict(frame=[0, 2, 1]), dict(lengths=[1, 6, 4]), dict(s=ref['s']+1),
                           dict(eye=ref['eye']+.01), dict(rot=ref['rot'][:, :, ::-1])]:
                np.savez(path, **(packet | change))
                with self.assertRaises(ValueError):
                    _gallery_packet(path, ref, 0, measured=True)

    def test_mismatched_trajectory_and_movie_not_published(self):
        from simulation.carmaker.pix_fit_detail import _gallery_route, _gallery_video
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            (work/'inputs').mkdir()
            poses = work/'inputs/poses.npz'
            np.savez(poses, s=np.arange(8621), eye=np.zeros((8621, 3)),
                     rot=np.repeat(np.eye(3)[None], 8621, 0), time=np.arange(8621)/12.)
            with self.assertRaisesRegex(ValueError, 'clock'):
                _gallery_route(poses)
            (work/'TM99-Pair.json').write_text(json.dumps(dict(candidate='trial', frames=8621, fps=10,
                                                              size=[1920, 600], poses_sha256='stale')))
            with self.assertRaisesRegex(ValueError, 'mismatched motion'):
                _gallery_video(work, 'trial', work, work/'other')
            self.assertFalse((work/'other').exists())

    def test_balanced_assignments_stay_attached_to_each_pair(self):
        from simulation.carmaker.pix_fit_detail import _gallery_pairs

        def run(seed):
            groups = [[dict(pair=['base', 'trial']) for _ in range(n)] for n in (62, 16)]
            _gallery_pairs(groups, seed)
            for group in groups:
                self.assertEqual(sum(x['candidate'] for x in group), len(group)//2)
                for row in group:
                    self.assertEqual(row['pair'][row['candidate']], 'trial')
            return groups
        self.assertEqual(run(43), run(43))
        self.assertNotEqual(run(43), run(917))

    def test_unpaired_inputs_fail_before_publishing(self):
        from simulation.carmaker.pix_fit_detail import blind_gallery
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('base', '../trial'):
                with self.assertRaises(ValueError):
                    blind_gallery(root, name, root)
            (root/'inputs').mkdir()
            np.savez(root/'inputs/poses.npz', s=np.arange(8621)[::-1])
            with self.assertRaisesRegex(ValueError, 'front route'):
                blind_gallery(root, 'trial', root)
            self.assertFalse((root/'index.html').exists())

    @unittest.skipUnless(os.getenv('TM99_GALLERY'), 'set TM99_GALLERY to the offline review directory')
    def test_all_native_outputs_and_route_associations(self):
        gallery = Path(os.environ['TM99_GALLERY'])
        work = Path(os.environ['TM99_HD_WORK'])
        html = (gallery/'index.html').read_text(encoding='utf-8')
        report = json.loads(html.split('id="gallery">', 1)[1].split('</script>', 1)[0])
        folders = [work/'next/trials'/name for name in ('base', report['name'])]
        runs = [np.load(folder/'hd.npy', mmap_mode='r') for folder in folders]
        with np.load(work/'inputs/poses.npz') as poses, np.load(work/'hd/check.npz') as check:
            route = poses['s']
            ids, s, photos = check['ids'], check['s'], check['photos']
        pairs = gallery/'pairs'
        if 'movie' in report:
            from simulation.carmaker.pix_fit_detail import _gallery_video
            self.assertEqual(_gallery_video(work, report['name'], gallery, gallery), report['movie'])
            np.testing.assert_allclose(report['stations'], route, rtol=0, atol=5.1e-5)
            self.assertEqual(len(report['stations']), 8621)
            for block in range(222):
                subset = route[(route >= block*48) & (route < (block+1)*48)]
                self.assertGreater(len(subset), 0)

        def verify(file, expected):
            image = cv.imread(str(pairs/file), cv.IMREAD_UNCHANGED)
            self.assertTrue(np.array_equal(image[:, :, ::-1], expected), file)

        self.assertEqual(len(report['measured']), 62)
        for row, i in zip(report['measured'], np.argsort(s, kind='stable')):
            self.assertEqual([row['camera'], row['capture']], ids[i].tolist())
            self.assertEqual(row['s'], s[i])
            self.assertEqual(row['frame'], np.argmin(abs(s[i]-route)))
            verify(row['photo'], photos[i])
            j = row['candidate']
            verify(row['pair'][j], runs[1][i])
            verify(row['pair'][1-j], runs[0][i])

        has_front = (folders[1]/'front-meta.npy').exists()
        self.assertEqual(len(report['front']), 16 if has_front else 0)
        for i, row in enumerate(report['front']):
            self.assertAlmostEqual(route[row['frame']], row['s'], delta=.01)
            for folder, j in zip(folders, (1-row['candidate'], row['candidate'])):
                frame, station = np.load(folder/'front-meta.npy')[i]
                self.assertEqual((frame, station), (row['frame'], row['s']))
                self.assertTrue((folder/f'front-{i:02}.png').read_bytes()
                                == (pairs/row['pair'][j]).read_bytes())


if __name__ == '__main__':
    unittest.main()
