"""Offline regression checks for the appearance-only TM99 builder."""
import base64
from concurrent.futures import ThreadPoolExecutor
import gzip
import hashlib
import json
import os
import sys
from pathlib import Path
import tempfile
import unittest

def setUpModule():
    global np, ph
    if sys.flags.no_site:
        system = '/usr/lib/python3/dist-packages'
        if system not in sys.path:
            sys.path.append(system)
            unittest.addModuleCleanup(sys.path.remove, system)
    import numpy as np
    from simulation.carmaker import pix_hybrid as ph


class FakeModel:
    def run(self, names, args):
        # Intentionally damage all pixels, including observed and unsupported regions.
        return [np.full_like(args['image'], 120)]


class HybridTests(unittest.TestCase):
    def test_only_supported_gaps_are_eligible(self):
        x = np.full((24, 128, 4), 100, 'u1')
        x[:, :, 3] = 0
        x[:, :10, 3] = 255
        support = np.ones(x.shape[:2], bool)
        support[:5] = False
        out, count, _ = ph.complete(FakeModel(), x, support)
        self.assertGreater(count, 0)
        np.testing.assert_array_equal(out[:5], x[:5])
        np.testing.assert_array_equal(out[:, :10], x[:, :10])
        np.testing.assert_array_equal(out[:, 80:], x[:, 80:])
        self.assertTrue(np.all(out[6:, 11:15, 3] == 158))
        x[:, :, :3] = 0
        out, count, rejected = ph.complete(FakeModel(), x, support)
        self.assertEqual(count, 0)
        self.assertGreater(rejected, 0)
        np.testing.assert_array_equal(out, x)
        x[:, :, 3] = 0
        self.assertEqual(ph.complete(None, x, support)[1], 0)

    def test_invalid_route_and_weights(self):
        with self.assertRaises(ValueError):
            ph.validate_path(np.zeros((42663, 16)))
        with self.assertRaisesRegex(ValueError, 'checksum'):
            ph.inpaint_model(Path(__file__))

    def test_covariance_color_and_cell_roundtrip(self):
        xy = np.array([[-.416, .012, 5], [-.11, .012, 5], [24.123, -35.321, 5.]])
        points = ph.gaussians(xy, np.array([[10, 90, 80], [30, 90, 80], [40, 50, 60]]),
                              np.array([9, 10, 5], 'u1'), .5, np.full(3, .05), .8)
        self.assertEqual(len(points), 2)
        self.assertGreater(points[0, 7], points[0, 8])
        self.assertEqual(points[0, 6], 10)
        with tempfile.TemporaryDirectory() as d:
            file = Path(d)/'field'
            cells = ph.pack_cells(file, points)
            raw = np.frombuffer(gzip.decompress(file.read_bytes()), 'u1').reshape(-1, 14)
            decoded = raw.view('<i2')[:, :3]*.01
            for x, y, z, start, count in cells:
                decoded[start:start+count] += [x, y, z]
            np.testing.assert_allclose(decoded, points[:, :3], atol=.00501)
            np.testing.assert_allclose(raw[:, 6:10], points[:, 3:7])
            np.testing.assert_allclose(.025*2**(raw[:, 10:13]/32), points[:, 7:10], rtol=.011)
            with self.assertRaises(ValueError):
                ph.gaussians(xy*np.nan, None, None, .5, None, .8)

    def test_sky_is_directional(self):
        rays = np.array([[1., 0, 0, 190, 190, 190], [-1., 0, 0, 255, 240, 240]]*300)
        sky = ph.environment(rays)
        self.assertGreater(int(sky[0, 0, 0]), int(sky[0, 64, 0]))
        np.testing.assert_allclose(sky[:, 0], sky[:, -1], atol=2)
        with self.assertRaises(ValueError):
            ph.environment([])


@unittest.skipUnless(os.getenv('TM99_HYBRID_WORK'), 'Needs the baked survey assets')
class BakedMapTests(unittest.TestCase):
    def test_payload_and_pixel_sources(self):
        import cv2
        w = Path(os.environ['TM99_HYBRID_WORK'])
        source = w.parent/'whole/static'
        asset = w.parent/'TM99-Hybrid.html'
        manifest = json.loads((w/'manifest.json').read_text())
        self.assertEqual(manifest['html'], ph.digest(asset))
        for name, digest in manifest['code'].items():
            self.assertEqual(digest, ph.digest(Path(ph.__file__).with_name(name)))
        seen = set()
        with asset.open('rb') as stream:
            for line in stream:
                if not line.startswith(b'<script type="application/octet-stream" id="b'):
                    continue
                header, data = line.split(b'">', 1)
                name = header.split(b'id="b')[-1].decode()
                self.assertNotIn(name, seen)
                seen.add(name)
                raw = base64.b64decode(data.split(b'<')[0], validate=True)
                self.assertEqual(hashlib.sha256(raw).hexdigest(), manifest['blocks'][name])
                self.assertEqual(ph.digest(w/'blocks'/name), manifest['blocks'][name])
        self.assertEqual(seen, set(manifest['blocks']))
        for k in ('path', 'shell'):
            self.assertEqual(ph.digest(source/k), manifest['blocks'][k])

        def decode(path):
            return cv2.imdecode(np.fromfile(path, 'u1'), cv2.IMREAD_UNCHANGED)

        def tile(i):
            image = decode(w/'blocks'/f't{i}')
            old = decode(source/f't{i}')
            self.assertEqual(image.shape, (min(256, 42662-i*256)*10, 1056, 4))
            road = image[:, :384, 3]
            self.assertTrue(np.all((road == 0) | (road == 255) | (road == 88)))
            self.assertTrue(np.all(np.any(road != 0, axis=1)))
            observed = cv2.resize(old[:, 288:, 3], (672, len(image)), interpolation=cv2.INTER_NEAREST)
            tag = image[:, 384:, 3]
            self.assertTrue(np.array_equal(observed > 0, tag == 255))
            self.assertTrue(np.all((tag == 0) | (tag == 158) | (tag == 255)))
            return [len(image), np.sum(tag == 158), np.sum(road == 88), np.sum(road == 0)]

        with ThreadPoolExecutor(4) as pool:
            rows, generated, estimated, missing = np.sum(list(pool.map(tile, range(ph.TILES))), axis=0)
        self.assertEqual(rows, 426620)
        self.assertGreater(generated, 0)
        self.assertEqual(estimated, manifest['scene']['textures']['road_estimated'])
        self.assertEqual(missing, manifest['scene']['textures']['road_void'])


if __name__ == '__main__':
    unittest.main()
