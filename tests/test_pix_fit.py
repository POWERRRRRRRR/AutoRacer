"""Offline TM99 reconstruction. External assets and CUDA are optional for unit tests."""
import json
import os
from pathlib import Path
import sys
import unittest


def setUpModule():
    global np, fit, world
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit as fit, pix_fit_world as world


class GeometryTests(unittest.TestCase):
    def test_projection_and_parallax(self):
        eye = np.array([44., 17., 6.])
        rot = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
        def project(delta, z):
            cam = fit.camera(eye+delta*rot[0], rot, 480, 300, 310, [237., 150.])
            p = cam[16:32].reshape(4, 4).T @ np.r_[eye+z*rot[2], 1.]
            return (p[:2]/p[3]+1)*[240, 150]-.5
        np.testing.assert_allclose(project(0, 2), [237., 150.], atol=.001)
        np.testing.assert_allclose(project(1, 10), [206., 150.], atol=.001)
        np.testing.assert_allclose(project(1, 20), [221.5, 150.], atol=.001)

    def test_refinement_preserves_survey_plane_and_other_layers(self):
        x = fit.seeds(np.zeros((3, 3)), np.ones((3, 3)), np.tile([0., 0., 1.], (3, 1)),
                      np.ones(3), np.zeros(3), .2, .6)
        cams = np.array([fit.camera(np.zeros(3), np.eye(3))])
        y, counts = fit.densify(x, np.ones(3, int), cams)
        np.testing.assert_array_equal(counts, [1, 4, 1])
        np.testing.assert_array_equal(y[[0, -1]], x[[0, -1]])
        np.testing.assert_allclose(y[1:5, :3].mean(0), x[1, :3], atol=1e-6)
        np.testing.assert_array_equal(y[1:5, 2], 0.)
        self.assertLess(y[1, 6], x[1, 6])

    def test_invalid_assets_never_reach_cuda(self):
        for bad in (np.empty((0, 24)), np.zeros((12, 23)), np.full((5, 24), np.nan),
                    np.zeros((1, 24))):
            with self.assertRaises(ValueError):
                fit.Tile(Path('/missing'), 'mip', bad)

    def test_only_mip_can_build_or_render(self):
        self.assertEqual(fit.METHODS, ('mip',))
        for removed in ('unregistered', 'surface', 'volume'):
            with self.assertRaises(ValueError):
                fit.Tile(Path('/missing'), removed, np.ones((3, 24)))
            with self.assertRaises(ValueError):
                fit.train(Path('/missing'), 1080, removed)

    def test_score_rejects_a_shifted_edge(self):
        a = np.zeros((64, 64, 3), 'u1')
        a[:, 22:] = 220
        np.testing.assert_allclose(fit.scores(a, a), [0, 1, 0], atol=1e-5)
        mae, similarity, gradient = fit.scores(np.roll(a, 4, axis=1), a)
        self.assertGreater(mae, 10)
        self.assertLess(similarity, .95)
        self.assertGreater(gradient, 0)


class RouteTests(unittest.TestCase):
    def test_course_camera_requires_its_own_video_clock_and_vehicle(self):
        from hashlib import sha256
        from tempfile import TemporaryDirectory

        with TemporaryDirectory() as work:
            scene = Path(work)
            series,run = scene/'series',scene/'combined-a'
            series.mkdir()
            run.mkdir()
            def put(path, data):
                path.write_text(data)
                return sha256(path.read_bytes()).hexdigest()
            log = ''.join(json.dumps(dict(tick=i,stamp_ns=i*20000000,
                                           eye=[0,i,1.5],rot=np.eye(3).tolist()))+'\n'
                          for i in (0,5,10))
            plant = ''.join(f'FRAME {i} {i*.02} 0 0 0 0 0 0 {i}\n' for i in range(11))
            csv = 'time_s,road_s_m,speed\n'+''.join(
                f'{i*.02},{10600+i*.2},{i}\n' for i in range(11))
            put(run/'metrics.csv',csv)
            camera = dict(width=960,height=600,hz=10,frames=3,lockstep=True,driving_input=False,
                          log_sha256=put(series/'camera.jsonl',log),
                          atlas_sha256=put(scene/'atlas.json','atlas'),
                          preview_sha256=put(scene/'TM99-CarMaker-full.mp4','movie'),
                          capture_ms_p50_p95_p99_max=[30,40,45,50],
                          wall_intervals_ms_p50_p95_p99_max=[80,120,150,180])
            summary = dict(run=run.name,finished=True,final_s_m=10602,
                           plant_sha256=put(run/'plant.txt',plant),
                           sensors=dict(total_ticks=11,mip_camera=camera))
            def load():
                put(series/'summary.json',json.dumps(summary))
                return fit._course_trip(series,scene)
            self.assertEqual(load(),dict(s=[10600,10601,10602],kmh=[0,18,36],capture=40,wall=120))
            route=fit._course_trip(series,scene,poses=True)
            self.assertEqual(route[1][1:5],[10601,0,5,1.5])
            self.assertEqual(route[-1][5:],np.eye(3).ravel().tolist())
            put(run/'metrics.csv',csv.replace('10601.0,5','10601.0,8'))
            with self.assertRaisesRegex(ValueError,'vehicle'):
                load()
            put(run/'metrics.csv',csv)
            camera['log_sha256']=put(series/'camera.jsonl',log.replace('100000000','110000000'))
            with self.assertRaisesRegex(ValueError,'frame'):
                load()
            camera['log_sha256']=put(series/'camera.jsonl',log)
            put(scene/'TM99-CarMaker-full.mp4','other')
            with self.assertRaisesRegex(ValueError,'evidence'):
                load()
            summary['finished']=False
            with self.assertRaisesRegex(ValueError,'completed'):
                load()

    def test_terminal_road_vertex_has_no_new_texture_interval(self):
        s = np.array([10400., 10657.56, 10657.81, 10658.06])
        np.testing.assert_array_equal(fit._road_intervals(s,10344,30),[0,1,2])
        self.assertEqual(len(fit._road_intervals(s,10632,30)),0)
        with self.assertRaises(ValueError):
            fit._road_intervals(s,10344,29)

    def test_one_owner_even_at_end_and_seams(self):
        s = np.array([0., 1., 46., 47.99, 48., 49.9, 50., 10656., 10658.065])
        owners = np.stack([fit.course_mask(s, j, 0.) for j in range(fit.COURSE_BLOCKS)])
        np.testing.assert_array_equal(owners.sum(0), 1)
        np.testing.assert_array_equal(owners.argmax(0), [0, 0, 0, 0, 1, 1, 1, 221, 221])
        halo = np.stack([fit.course_mask(s, j) for j in range(fit.COURSE_BLOCKS)])
        np.testing.assert_array_equal(halo.sum(0), [1, 1, 2, 2, 2, 2, 1, 1, 1])
        with self.assertRaises(ValueError):
            fit.block_center(222)
        with self.assertRaises(ValueError):
            fit.course_mask(s, 0, 25)

    def test_seam_blends_same_position_only(self):
        a = np.arange(3, dtype='u1').reshape(3, 1, 1, 1)
        b = a+50
        s = np.array([46., 48., 50.])
        out, difference = fit.seam(s, 48., a, b)
        np.testing.assert_array_equal(out.ravel(), [0, 26, 52])
        np.testing.assert_array_equal(difference, 50.)
        with self.assertRaises(ValueError):
            fit.seam(s, 48., a, b[:-1])
        with self.assertRaises(ValueError):
            fit.seam(s+5, 48., a, b)


class DetailTests(unittest.TestCase):
    def test_sampling_confidence_is_not_a_single_view_sharpness_proxy(self):
        from simulation.carmaker.pix_fit_detail import scale_confidence
        low = np.array([np.inf, 1., 1., 2., 1.])
        high = np.array([0., 5., 1., 2.2, 2.])
        score = scale_confidence(low, high, np.array([0, 2, 5, 3, 8]))
        np.testing.assert_allclose(score[:2], 0.)
        self.assertLess(score[2], .15)
        self.assertAlmostEqual(score[3], .5, places=5)
        self.assertGreater(score[4], .99)

    def test_two_images_do_not_invent_detail_from_duplicates_or_occlusion(self):
        from simulation.carmaker.pix_fit_detail import _bracket
        rng = np.random.default_rng(42)
        frame = rng.integers(0, 255, (96, 192, 3), dtype='u1')
        valid = np.ones(frame.shape[:2], bool)
        left = (frame, None, valid)
        for right in [left, (255-frame, None, ~valid)]:
            registered, fused, _ = _bracket(left, right, .5)
            np.testing.assert_array_equal(registered, frame)
            np.testing.assert_array_equal(fused, frame)
        with self.assertRaises(ValueError):
            _bracket(left, left, 1.)

    def test_no_anchor_background_cannot_mask_landscape(self):
        grey = np.zeros((10, 24), 'f')
        grey[:, 14] = 1.8*241/585
        grey[:, 13] = .9
        dark = grey.copy()
        measured = grey.copy()
        measured[0, 14] = .6*241/585
        measured[:, 3] = 1.
        for layers in [[dark, measured], [measured, dark]]:
            kept = fit._combine_distance(layers, True)
            self.assertEqual(len(kept), 1)
            np.testing.assert_array_equal(kept[0], measured)
        self.assertEqual(len(fit._combine_distance([grey, dark], True)), 2)

    def test_measured_road_masks_only_a_visible_far_layer(self):
        road = object.__new__(fit.Road)
        sky = np.full((12, 20, 3), 250, 'u1')
        tex = np.full_like(sky, 63)
        valid = np.ones(sky.shape[:2], bool)
        valid[:, -1] = False
        road.project = lambda *_: (tex, valid, np.full_like(sky, 25))
        visible = np.zeros_like(sky)
        visible[:, :14, 1] = 255
        visible[:, -1, 1] = 255
        road.occlude_far = False
        np.testing.assert_array_equal(road.resolve(sky, None, visible)[0], sky)
        road.occlude_far = True
        actual, _ = road.resolve(sky, None, visible)
        np.testing.assert_array_equal(actual[:, :10], tex[:, :10])
        np.testing.assert_array_equal(actual[:, 14:], sky[:, 14:])

    def test_shared_opacity_preserves_transmission(self):
        a = np.array([0., .1, .4, .8, .99])
        for t in np.linspace(0., 1., 9):
            left = 1-fit._blend_opacity(a, t)
            right = 1-fit._blend_opacity(a, 1-t)
            np.testing.assert_allclose(left*right, 1-a)

    def test_registration_does_not_invent_paint(self):
        pic = np.full((10, 150, 3), 120, 'u1')
        weights = np.ones(pic.shape[:2], 'f')
        target = np.full(10, 70., 'f')
        out, _ = fit._registered_strip(pic.copy(), weights.copy(), target, 1)
        np.testing.assert_array_equal(out, pic)
        pic[:, 74:79] = [240, 234, 124]
        warped, _ = fit._registered_strip(pic.copy(), weights.copy(), target, 1)
        mid, good = fit._paint_centroid(warped, weights>0, 1)
        self.assertTrue(good.all())
        np.testing.assert_allclose(mid, target)
        target[:] = np.nan
        out, _ = fit._registered_strip(pic.copy(), weights.copy(), target, 1)
        np.testing.assert_array_equal(out, pic)

    def test_colour_prior_cannot_create_structure_on_flat_material(self):
        a = np.full((32, 32, 3), 130, 'u1')
        candidate = a.astype('f')
        candidate[::2, ::2] += 180.
        np.testing.assert_array_equal(fit._prior_residual(a, candidate), a)
        a[:, :16] = 185
        generated = fit._prior_residual(a, candidate)
        self.assertLessEqual(np.max(np.abs(generated.astype('i2')-a)), 21)

    def test_same_ray_with_changed_pixel_centres(self):
        eye = np.zeros((1, 3))
        meta = dict(eye=eye, rot=np.eye(3)[None])
        for ratio in [1, 2, 3]:
            cam = fit.body_camera(meta, 0, eye[0], ratio)
            q = cam[16:32].reshape(4, 4).T@np.array([0., 0., 2., 1.])
            coords = (q[:2]/q[3]+1)*np.array([240, 150])*ratio
            np.testing.assert_allclose(coords/ratio-.5, [236.8086, 150.66855], atol=.0001)


@unittest.skipUnless(os.getenv('TM99_HD_WORK'), 'no HD bundle')
class NativeRoute(unittest.TestCase):
    def test_repeat_views_share_support_without_reference_donors(self):
        work = Path(os.environ['TM99_HD_WORK'])
        hd = work/'hd'
        info = json.loads((hd/'repeat.json').read_text())
        rows = sorted([row for section in info['sections'] for row in section['frames']],
                      key=lambda row:row['index'])
        self.assertEqual([row['index'] for row in rows], list(range(62)))
        truth = np.load(hd/'check.npz')
        held = set(truth['hashes'])
        for i, row in enumerate(rows):
            self.assertEqual(row['id'], truth['ids'][i].tolist())
            obs = np.load(hd/'repeat'/f'{i:02d}.npz')
            pair = np.load(hd/'registered'/f'{i:02d}.npz')
            source = np.load(hd/'input'/f"{json.loads(str(obs['info']))['j']:03d}.npz")
            available = dict(zip(source['idx'], source['hashes']))
            self.assertTrue(all(available[k] not in held for k in obs['ids']))
            self.assertEqual(row['pair'][0], obs['ids'][0])
            self.assertTrue(row['pair'][1] in [*obs['ids'], -1])
            mask = obs['mask']
            self.assertEqual(mask.sum(), row['coverage'])
            if i in [0,9,18,25,35,40,53,55,61]:
                check = obs['truth'][mask].astype('i2')
                for k, image in enumerate([*obs['predictions'], *pair['predictions']]):
                    sample = image[mask].astype('i2')
                    self.assertAlmostEqual(np.abs(check-sample).mean(), row['scores'][k][0], places=4)
        stats = np.asarray([r['scores'] for r in rows])
        np.testing.assert_allclose(stats.mean(0), info['summary']['mean'])
        self.assertEqual((stats[:,4,1]>stats[:,0,1]).sum(), info['summary']['better'][4][1])

    def test_measurements_and_inference_are_separate(self):
        hd = Path(os.environ['TM99_HD_WORK'])/'hd'
        truth = np.load(hd/'check.npz')
        held = set(truth['hashes'])
        self.assertEqual(len(held), 62)
        blocks = [21, 22, 23, 27, 28, 29, 35, 36, 70, 71, 85, 86, 102, 115, 186, 195]
        for j in blocks:
            stem = f'{j:03d}'
            raw = np.load(hd/'input'/(stem+'.npz'))
            self.assertFalse(held.intersection(raw['hashes']))
            road = np.load(hd/'models'/(stem+'-road.npz'))
            np.testing.assert_array_equal(road['idx'], raw['idx'])
            self.assertFalse(((road['counts']<2)&(road['weight']>0)).any())
            prior = hd/'models'/(stem+'-prior.npz')
            if prior.exists():
                a = np.load(hd/'models'/(stem+'-native.npz'))
                b = np.load(prior)['x']
                start, end = a['counts'][0], a['counts'].sum()
                x = a['x']
                np.testing.assert_array_equal(x[:start], b[:start])
                np.testing.assert_array_equal(x[end:], b[end:])
                np.testing.assert_array_equal(x[:, :3], b[:, :3])
                np.testing.assert_array_equal(x[:, 6:], b[:, 6:])
                self.assertLess(np.max(np.abs(x[:, 3:6]-b[:, 3:6])), .10501)
                if j in (22, 35, 70):
                    supported = np.load(hd/'models'/(stem+'-coverage.npz'))
                    confidence = supported['confidence']
                    self.assertTrue(np.isfinite(confidence).all())
                    self.assertTrue(np.all(confidence[supported['hits']<3]==0.))
                    self.assertTrue(np.any(confidence>.99))
                    self.assertTrue(np.any(confidence<.01))
                    changed = np.load(hd/'models'/(stem+'-selective.npz'))['x']
                    np.testing.assert_array_equal(changed[:, :3], x[:, :3])
                    np.testing.assert_array_equal(changed[:, 6:], x[:, 6:])
                    self.assertGreater(np.max(np.abs(changed[:, 3:6]-b[:, 3:6])), .001)

    def test_same_pose_metrics_and_real_frame_clock(self):
        work = Path(os.environ['TM99_HD_WORK'])
        hd = work/'hd'
        data = json.loads((hd/'report.json').read_text())
        labels = np.load(hd/'check.npz')['photos']
        entries = sorted(data['records'], key=lambda r:r['index'])
        self.assertEqual([r['index'] for r in entries], list(range(62)))
        for j in [22, 35, 70, 85, 86, 102, 115, 186, 195]:
            record = np.load(hd/'render'/f'{j:03d}-native-side.npz')
            indices = record['indices']
            errors = np.abs(record['views'].astype('i2')-labels[indices]).mean((2, 3, 4))
            for k, idx in enumerate(indices):
                np.testing.assert_allclose(errors[:, k], np.asarray(entries[idx]['metrics'])[:3, 0], atol=1e-5)
        self.assertEqual(len(data['motion']), 7)
        self.assertIn('supported', data['summary'])
        chapters = json.loads((hd/'corrected/chapters.json').read_text())
        self.assertEqual(len(chapters), 11)
        errors = np.load(hd/'corrected/decode.npy')
        self.assertEqual(len(errors), sum(ch['frames'] for ch in chapters))
        self.assertLess(max(errors), 12)
        for j in [21, 22, 27, 28, 35, 70, 85, 102, 115, 186, 195]:
            meta = np.load(hd/'corrected'/f'{j:03d}.npz')
            np.testing.assert_array_equal(np.diff(meta['indices']), 2)
            np.testing.assert_allclose(np.diff(meta['time']), .04)
            self.assertLess(meta['s'][0], meta['center'])
            self.assertGreater(meta['s'][-1], meta['center'])


@unittest.skipUnless(os.getenv('TM99_COURSE_WORK'), 'no full course')
class CompleteRoute(unittest.TestCase):
    def test_full_ownership_and_independent_pixel_errors(self):
        root = Path(os.environ['TM99_COURSE_WORK'])
        meta = np.load(root/'inputs/poses.npz')
        out = root/'native'
        raw = np.load(out/'samples.npz')
        timing = np.load(out/'timing.npz')
        np.testing.assert_array_equal(raw['idx'], np.arange(192))
        np.testing.assert_array_equal(meta['ids'], raw['ids'])
        np.testing.assert_array_equal(meta['s'], timing['s'])
        self.assertEqual(len(meta['s']), 8621)
        self.assertEqual(len(set(timing['seams'][:, 1])), 221)
        self.assertEqual(len(set(timing['seams'][:, 0])), 706)
        # Each lookup into the NPZ archive reads the entire image array.
        references, truth, scores = raw['images'], raw['truth'], raw['scores']
        self.assertEqual(references.shape, (192, 1, 192, 320, 3))
        self.assertEqual(timing['seams'].shape, (706, 3))
        self.assertEqual(set(json.loads((out/'summary.json').read_text())['methods']), {'mip'})
        for i in range(192):
            expected = np.abs(references[i].astype('i2')-truth[i]).mean((1, 2, 3))
            np.testing.assert_allclose(expected, scores[i, :, 0], atol=1e-5)
        # Away from the seam each rendered pixel must survive the assembly.
        for m, method in enumerate(fit.METHODS):
            film = np.load(out/f'{method}.npy', 'r')
            self.assertEqual(film.shape, (8621, 300, 480, 3))
            for j in [0, 1, 22, 70, 102, 115, 195, 221]:
                folder = root/'results'/f'{j:03d}-{method}'
                sample = np.load(folder/'metrics.npz')
                i = len(sample['frames'])//2
                k = sample['frames'][i]
                self.assertNotIn(k, timing['seams'][:, 0])
                images = fit._pixels(folder/'rgb.zst', (len(sample['frames']), 300, 480, 3))
                np.testing.assert_array_equal(film[k], images[i])
                np.testing.assert_array_equal(references[sample['test'], m], sample['side'])

    @unittest.skipUnless(os.getenv('TM99_FIT_WORK') and os.getenv('TM99_VISUAL') and
                         os.getenv('TM99_OPTICAL'), 'needs CUDA and survey assets')
    def test_render_new_camera_without_video(self):
        root = Path(os.environ['TM99_COURSE_WORK'])
        # Change the optical centre at a fixed orientation, then return to the
        # original pose. The scene API receives no RGB frames or trajectory.
        folder = root/'results/000-mip'
        with np.load(folder/'metrics.npz') as meta, np.load(folder/'field.npz') as data, \
                np.load(root/'results/000-context.npz') as ctx:
            pose = meta['body'][0]
            rotation = pose[:16].reshape(4, 4).T[:3, :3]
            other = fit.camera(pose[32:35]+.65*rotation[0], rotation, 480, 300,
                               313.16571, [236.8086, 150.66855])
            with fit.Scene(Path(os.environ['TM99_FIT_WORK']), Path(os.environ['TM99_VISUAL']),
                           Path(os.environ['TM99_OPTICAL']), fit.block_center(0),
                           'mip', data, ctx) as scene:
                a = scene.render(pose)[0]
                b = scene.render(other)[0]
                np.testing.assert_array_equal(scene.render(pose)[0], a)
                self.assertGreater(np.abs(a.astype('f')-b).mean(), 1.)


@unittest.skipUnless(os.getenv('TM99_FIT_WORK'), 'no downloaded experiment')
class FittedTiles(unittest.TestCase):
    def test_split_replay_and_aggregate(self):
        root = Path(os.environ['TM99_FIT_WORK'])
        report = json.loads((root/'comparison.json').read_text())
        raw = []
        for c in fit.CENTERS:
            ref = np.load(root/f'test-{c}.npz')
            self.assertFalse(set(map(tuple, ref['ids'])) & set(map(tuple, ref['train_ids'])))
            raw.extend(map(tuple, ref['ids']))
            for m in fit.METHODS:
                folder = root/'results'/f'{c}-{m}-detail'
                rgb = np.load(folder/'resolved.npy')
                np.testing.assert_array_equal(rgb[6], rgb[22])
                self.assertGreater(np.abs(rgb[0].astype('f')-rgb[12]).mean(), .1)
                held = np.load(folder/'side-1500.npy')
                score = np.abs(held.astype('i2')-ref['rgb']).mean(axis=(1, 2, 3))
                rows = [p for p in report['pairs'] if p['center']==c and
                        p['method']==m and p['stage']=='detail']
                self.assertEqual(len(rows), 1)
                np.testing.assert_allclose(score, np.array(rows[0]['values'])[:, 0], atol=1e-5)
        self.assertEqual(len(raw), 62)
        self.assertEqual(len(set(raw)), len(raw))

    def test_odd_primitive_count_and_bad_buffers(self):
        root = Path(os.environ['TM99_FIT_WORK'])
        x = fit.seeds(np.array([[0., 0., 2.]]), np.array([[255., 0., 0.]]),
                      np.array([[0., 0., 1.]]), np.array([.25]), np.zeros(3), .5, .8)
        cam = fit.camera(np.zeros(3), np.eye(3), 64, 48)
        cam[35:38] = 0
        for m in fit.METHODS:
            with fit.Tile(root, m, x, 64, 48) as scene:
                img = scene.step(cam)
                self.assertGreater(int(img[24, 32, 0]), 100)
                target = np.zeros((3, 48, 64), 'u1')
                with self.assertRaises(ValueError):
                    scene.step(cam, target[:, :, :-1])
                with self.assertRaises(ValueError):
                    scene.step(cam[:-1])
                scene.step(cam, target, 1, .9)
                self.assertTrue(np.isfinite(scene.save()).all())
            with self.assertRaises(ValueError):
                scene.step(cam)


class WorldTests(unittest.TestCase):
    def test_motion_pair_checks_pose_and_carries_history_between_packets(self):
        import tempfile
        t = np.arange(101)
        route = dict(s=t.astype('f'),eye=np.zeros((101,3)),rot=np.repeat(np.eye(3)[None],101,0))
        with tempfile.TemporaryDirectory() as folder:
            old,new = [Path(folder)/s for s in ('old','new')]
            old.mkdir()
            new.mkdir()
            for j,indices in ((0,t[:100]),(100,t[100:])):
                frame = np.full((len(indices),150,240,3),j,'u1')
                filename = f'{j:05d}.npz'
                np.savez(old/filename,sample=frame)
                packet = dict(sample=frame,frame=indices,ms=np.ones(len(indices)),checks=np.empty((0,4)),
                              **{k:v[indices] for k,v in route.items()})
                np.savez(new/filename,**packet)
            blocks=list(world.paired_route_blocks(route,old,new))
            np.testing.assert_array_equal(blocks[1][1],[[100,100]])
            for bad,msg in [({'s':[99]},'camera route'),({'frame':[101]},'motion pair'),
                            ({'ms':[np.nan]},'motion pair')]:
                np.savez(new/filename,**dict(packet,**bad))
                with self.assertRaisesRegex(ValueError,msg):
                    list(world.paired_route_blocks(route,old,new))

    def test_detail_pairs_preserve_measured_center_and_direction(self):
        from simulation.carmaker.pix_fit_detail import apply_splits
        x = np.zeros((12,32),'u1')
        ids = np.array([2,6],dtype='i')
        left,right = x[ids].copy(), x[ids].copy()
        left[:,:12] = np.full((2,3),-.012,'f').view('u1')
        right[:,:12] = np.full((2,3),.012,'f').view('u1')
        out = apply_splits(x,ids,left,right)
        self.assertEqual(out.shape,(14,32))
        np.testing.assert_array_equal(out[ids],left)
        np.testing.assert_array_equal(out[12:],right)
        self.assertFalse(x.any())
        for invalid in ([2,2],[-1,3],[2,12],[6,2]):
            with self.assertRaises(ValueError):
                apply_splits(x,np.array(invalid),left,right)
        for index in [3,16,25]:
            bad=right.copy()
            bad[0,index]=255
            with self.assertRaises(ValueError):
                apply_splits(x,ids,left,bad)

    def test_split_rejects_unverified_calibration_before_cuda(self):
        from simulation.carmaker.pix_fit_detail import _split_radiance
        page = np.zeros((20,32),'u1')
        poses = np.zeros((3,17))
        images = np.zeros((3,768,1024),'u1')
        for cams,data in [(poses[:2],images[:2]),(poses,images[:,:,:512]),
                           (poses[:,:12],images),(poses+np.inf,images)]:
            with self.assertRaises(ValueError):
                _split_radiance(None,page,cams,data,3)

    def test_resize_keeps_invalid_sizes_out_of_gl(self):
        a = world.World.__new__(world.World)
        for w,h in [(0,100),(True,300),(10,-1),(12,3.4)]:
            with self.assertRaises(ValueError):
                a.resize(w,h)

    def test_native_rebake_cannot_overwrite_source_or_select_wrong_level(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for target, blocks, layers in [(root, [1], [0]), (root/'out', [1,1], [0]),
                                           (root/'out', [1], [2]), (root/'out', [False], [0])]:
                with self.assertRaisesRegex(ValueError, 'invalid native bake'):
                    world.native_pages(root, target, None, blocks, None, None, [], layers=layers)

    @unittest.skipUnless(all(os.getenv('TM99_'+s) for s in ('COURSE_WORK','VISUAL','HD_WORK')),
                         'requires survey and real Mip fields')
    def test_native_rebake_preserves_world_support_and_rejects_held_sources(self):
        import tempfile
        import gzip
        f = Path(os.environ['TM99_COURSE_WORK'])
        hd = Path(os.environ['TM99_HD_WORK'])/'hd'
        visual = Path(os.environ['TM99_VISUAL'])/'atlas.npz'
        original = f/'refine/work'
        meta = json.loads((original/'atlas.json').read_text())
        with np.load(f/'inputs/poses.npz') as small, np.load(hd/'check.npz') as large:
            held = np.unique(np.vstack((small['ids'],large['ids'])),axis=0)
        with np.load(visual) as sources:
            invalid = sources['row'][:1,[0,5]]
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            (out/'tiles').mkdir()
            def bake(ids):
                world.native_pages(original,out,hd/'models',[21],visual,f/'world/work/balance.json',
                                   ids,layers=(5,))
            for ids in (invalid, held[:,0], held[:0]):
                with self.assertRaises(ValueError):
                    bake(ids)
                self.assertFalse((out/'atlas.json').exists())
                self.assertFalse(list((out/'tiles').iterdir()))
            bake(held)
            result = json.loads((out/'atlas.json').read_text())
            for name in ('anchors','roads','probes','appearance','ranges'):
                self.assertEqual(result[name],meta[name])
            changed = [b for a,b in zip(meta['fields'],result['fields']) if a!=b]
            self.assertEqual([b['name'] for b in changed],['b021'])
            raw, = world._asset(out/'tiles',changed[0])
            self.assertEqual(len(gzip.decompress(raw)),32*changed[0]['n'])
            with self.assertRaisesRegex(ValueError, 'overwrite'):
                bake(held)

    def test_signed_cells_and_overlap_solution(self):
        key = world._cells(np.array([[-.001,0,0],[0,0,0],[.1,.4,0],[.1,.1,.1]]),.25)
        self.assertEqual(len(set(key)),3)
        self.assertEqual(key[1],key[3])
        x = world.solve_balance([[0,1,800,.08,0.,0.]],3)
        self.assertTrue(0<x[0,0]<=.045)
        self.assertLess(abs(x[0,0]-x[1,0]-.08),.08)
        np.testing.assert_array_equal(x[2],0)
        poses = np.zeros((3,6),'f')
        poses[:,0] = [0,.05,1]
        merged,n = world.consensus(poses.copy(),np.arange(3),poses,np.ones(3),
                                   np.array([1.,.9,1.]),np.array([0,0,1]))
        self.assertEqual((len(merged),n),(2,1))
        self.assertAlmostEqual(merged[0,0],.018,places=6)
        self.assertEqual(merged[1,0],1.)

    def test_continuous_probes_and_acquisitions(self):
        grid = np.zeros((19,3))
        grid[:,0] = np.arange(-9,10)*12
        colors = np.linspace(0,1,19)
        def observed(x):
            i,w = world.probe_blend(grid,np.array([x,0,0]))
            self.assertAlmostEqual(w.sum(),1.)
            return w@colors[i]
        for x in (0,6,12):
            self.assertAlmostEqual(observed(x-.00001),observed(x+.00001),places=5)
        centers = grid[:,None,:]
        weights = world.visibility(centers,np.zeros(3))
        self.assertAlmostEqual(sum(weights),1.)
        self.assertEqual(np.count_nonzero(weights),3)
        self.assertEqual(weights[8],weights[10])
        self.assertEqual(world.visibility(centers,np.array([0,0,30])).sum(),0)

    def test_crossing_rejects_missing_duplicate_and_one_byte_difference(self):
        s = np.arange(10658)
        checks = np.array([[i,d,0,0] for i in range(48,10656,48) for d in (-1,1)])
        self.assertEqual(len(world.boundary_checks(checks,s)),221)
        with self.assertRaises(ValueError):
            world.boundary_checks(checks[:-1],s)
        broken = checks.copy()
        broken[3] = broken[2]
        with self.assertRaises(ValueError):
            world.boundary_checks(broken,s)
        checks[42,3] = 1
        with self.assertRaises(ValueError):
            world.boundary_checks(checks,s)

    def test_camera_rejects_invalid_pose_before_reading_assets(self):
        a = world.World.__new__(world.World)
        for rot in (np.diag([1,1,-1]),np.zeros((3,3)),np.full((3,3),np.nan)):
            with self.assertRaises(ValueError):
                a.render(np.zeros(3),rot)
        with self.assertRaises(ValueError):
            a.render([0,0,np.inf],np.eye(3))
        with self.assertRaises(ValueError):
            a.render([0,0,0],np.eye(3),(-1,1,0,0))

    @unittest.skipUnless(os.environ.get('TM99_COURSE_WORK'),'requires offline full world')
    def test_world_has_no_missing_lod_camera_group_or_road_section(self):
        root = Path(os.environ['TM99_COURSE_WORK'])/'refine/work/atlas.json'
        m = json.loads(root.read_text())
        fit._validate_world(m)
        fit._validate_world(dict(m,supportFilter=[.76,4.6,.14,.18]))
        for bad in ([],[0,0,0],[0,0,-1,0],[0,0,.3,1.1],[np.nan,1,1,0],[0,'a',0,0]):
            with self.assertRaisesRegex(ValueError,'angular filter'):
                fit._validate_world(dict(m,supportFilter=bad))
        fit._validate_world(dict(m,viewGuard=[27.,8.,0.]))
        for bad in ([],[0.,0.],[.5,1,1],[46,0,1],[24,9,0],[1,0,-.1],[True,0,0],[1,np.nan,0]):
            with self.assertRaisesRegex(ValueError,'viewing cone'):
                fit._validate_world(dict(m,viewGuard=bad))
        for k in ('roads','anchors','fields'):
            with self.assertRaises(ValueError):
                fit._validate_world(dict(m,**{k:m[k][1:]}))
        # The right number of files is insufficient if a ground page has
        # been assigned the acquisition support of another curve.
        m['fields'][-1],m['fields'][-2] = m['fields'][-2],m['fields'][-1]
        with self.assertRaises(ValueError):
            fit._validate_world(m)
        m['fields'][-1],m['fields'][-2] = m['fields'][-2],m['fields'][-1]
        m['ranges'][1][0] += 1
        with self.assertRaises(ValueError):
            fit._validate_world(m)


    def test_direction_trust_is_continuous_and_not_driven_by_route_index(self):
        grid = np.zeros((21,3))
        grid[:,0] = np.linspace(-10.,10.,len(grid))
        eye = np.zeros(3)
        x = world.acquisition_axis(grid,eye)
        y = world.acquisition_axis(grid[:,[1,0,2]],eye)
        np.testing.assert_allclose(x,[1.,0.],atol=1e-7)
        np.testing.assert_allclose(x,-y,atol=1e-7)
        np.testing.assert_allclose(x,world.acquisition_axis(grid[::-1],eye))
        joint = np.concatenate([grid,grid[:,[1,0,2]]])
        np.testing.assert_allclose(world.acquisition_axis(joint,eye),0.,atol=1e-7)
        np.testing.assert_array_equal(world.acquisition_axis(grid,eye+80.),[0.,0.])
        for direction in (1.,-1.):
            near = world.acquisition_axis(grid,np.array([direction*12.0001,0,0]))
            far = world.acquisition_axis(grid,np.array([direction*11.9999,0,0]))
            np.testing.assert_allclose(near,far,atol=1.e-6)

    def test_native_visibility_order_for_six_layers(self):
        import ctypes as C
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            lib = Path(tmp)/'sort.so'
            subprocess.run(['g++','-O3','-march=native','-shared','-std=c++17','-fPIC',
                            str(Path(world.__file__).with_name('pix_fit_sort.cpp')),'-o',str(lib)],
                           check=True)
            order = C.CDLL(str(lib)).order_visible_soa
            order.argtypes = [C.c_void_p,C.c_int,C.c_void_p,C.c_int,C.c_void_p,C.c_void_p,C.c_void_p]
            order.restype = C.c_int
            rng = np.random.default_rng(731)
            pos = rng.integers(-110,111,(3,258),dtype='i4').astype('f')
            pos[:,::11] = np.array([[1.],[2.],[18.]])
            pos[:,1::19] = np.array([[1.],[2.],[-100.]])
            raw = np.full(258,0xffffffff,'u4')
            pose = np.r_[1.,2.,3.,np.eye(3).ravel()].astype('f')
            spans = np.array([[i*43,(i+1)*43,i] for i in range(6)],'i4')
            bands = np.array([*world.RANGES,world.FAR_RANGE,[0,0,27,44],[0,0,1070,1180]],'f')
            n = order(pos.ctypes.data,258,spans.ctypes.data,len(spans),
                      bands.ctypes.data,pose.ctypes.data,raw.ctypes.data)
            reference = []
            for i,(x,y,z) in enumerate((pos.T-pose[:3])):
                lo,_,_,hi = bands[i//43]
                if (z>.22 and abs(x)<=1.45*z and abs(y)<=1.07*z and lo**2<=x*x+y*y+z*z<hi**2):
                    reference.append(i)
            reference.sort(key=lambda i:-pos[2,i])
            np.testing.assert_array_equal(raw[:n],[i|((i//43)<<28) for i in reference])
            self.assertTrue(np.all(raw[n:]==0xffffffff))

    def test_surface_protects_markings_and_rejects_invalid_coverage(self):
        from simulation.carmaker.pix_fit_surface import correct
        strip = np.full((480,384,4),118,'u1')
        strip[:,:,3] = 9
        strip[:,182:192,:3] = [247,236,142]
        strip[:,43:46,:3] = [230,226,220]
        strip[189:215,200:260,3] = 0
        strip[242:244,45:165,:3] = 34
        strip[:,60:160,:3] += ((np.arange(480)//25)%2*8).astype('u1')[:,None,None]
        obs = np.zeros((120,96,4),'f')
        obs[:] = [610,5*122**2,5,5]
        out,locked = correct(strip,obs)
        self.assertTrue(np.array_equal(out[locked],strip[:,:,:3][locked]))
        for rows,cols in ((slice(None),slice(182,192)),(slice(None),slice(43,46)),
                          (slice(189,215),slice(200,260)),(slice(242,244),slice(45,165))):
            np.testing.assert_array_equal(out[rows,cols],strip[rows,cols,:3])
        mask = abs(np.arange(480)-243)>8
        self.assertLess(np.std(out[mask,70:150,1]),np.std(strip[mask,70:150,1])*.5)
        obs[0] = [470,5*94**2,5,5]
        other = correct(strip,obs)[0]
        np.testing.assert_array_equal(other[-144:],out[-144:])
        self.assertFalse(np.array_equal(other[:20],out[:20]))
        obs[0,0,0] = np.nan
        for error in (obs[:-1],obs[:,:,:3],obs):
            with self.assertRaises(ValueError):
                correct(strip,error)


if __name__ == '__main__':
    unittest.main()
