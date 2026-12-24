"""Check the two-return survey before any photographs or held scans are used."""
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


def setUpModule():
    global np, sheet
    path = '/usr/lib/python3/dist-packages'
    if sys.flags.no_site and path not in sys.path:
        sys.path.append(path)
        unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_sheet as sheet


class SurveyLayers(unittest.TestCase):
    def test_consensus_can_recover_a_hole_but_cannot_cross_an_edge(self):
        z = np.full((7, 11), 6., 'f')
        z[:, 6:] = 9.
        q = np.ones_like(z)
        q[3, 2] = 0
        q[2:5, 5:7] = 0
        depth, confidence, repaired = sheet.supported_sheet(z, q, 3., 16.)
        self.assertTrue(repaired[3, 2])
        self.assertEqual(float(depth[3, 2]), 6.)
        self.assertEqual(float(confidence[3, 5]), 0.)
        with self.assertRaises(ValueError):
            sheet.supported_sheet(z, q[:-1], 3., 16.)

    def test_rear_is_separated_and_never_created_on_blank_primary(self):
        front = np.full((6, 8), 4., 'f')
        front[3, 2] = 0
        back = np.full_like(front, 4.1)
        back[:, 4:] = 5.
        z, _, _ = sheet.supported_sheet(back, np.ones_like(front), 3., 16., front=front)
        self.assertFalse(z[:, :4].any())
        self.assertTrue((z[:, 4:] == 5).all())
        front[2, 5] = 0
        z, _, _ = sheet.supported_sheet(back, np.ones_like(front), 3., 16., front=front)
        self.assertEqual(z[2, 5], 0.)

    def test_stable_keeps_primary_and_uses_directional_support(self):
        front = np.array([[4., 0., 4., 4., 4.]], 'f')
        original = front.copy()
        weak = np.array([[6., 6., 4.2, 6., 6.]], 'f')
        votes = [(weak, np.full_like(front, .34)), (front, np.ones_like(front))]
        observations = np.stack([weak, np.ones_like(front)], axis=-1)
        observations[:, 3:, 1] = 0
        z, _ = sheet.select_behind(front, votes, [observations, observations])
        np.testing.assert_array_equal(z, [[6., 0., 0., 0., 0.]])
        np.testing.assert_array_equal(front, original)
        with self.assertRaises(ValueError):
            sheet.select_behind(front, votes, [observations])

    def test_native_scan_separation_frame_support_and_reference_isolation(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            exe = root/'sheet'
            source = Path(sheet.__file__).with_suffix('.cpp')
            subprocess.run(['g++', '-std=c++17', str(source), '-o', str(exe)], check=True)
            dtype = [('s', 'f4'), ('lateral', 'f4'), ('height', 'f4'), ('frame', 'u4')]
            rows = [(x/8., distance, y/8.-1., 1)
                    for x in range(6) for y in range(20, 26) for distance in (4., 8.)]
            # Frame IDs start at one again on the second acquisition.
            np.array(rows + [(0., -7., 1., 1)]*90, dtype).tofile(root/'up.train')
            np.array(rows, dtype).tofile(root/'down.train')
            def run(path, output, phase):
                subprocess.run([str(exe), str(path), str(root/output), '6', phase],
                               check=True, stdout=subprocess.PIPE)
            run(root, 'modes', 'modes')
            run(root/'modes', 'selected', 'resolve')
            z = np.fromfile(root/'selected', 'f').reshape(2, 6, 81, 2, 2)
            np.testing.assert_array_equal(z[0, 3, 22, :, 0], [4., 8.])
            self.assertFalse(z[1].any())
            # A strong but contradictory reference file cannot affect production.
            np.array(rows*8, dtype).tofile(root/'up.held')
            run(root, 'another', 'modes')
            self.assertEqual((root/'modes').read_bytes(), (root/'another').read_bytes())
            # The previous single-layer cache contract remains available.
            run(root/'up.train', 'single', '0')
            self.assertEqual((root/'single').stat().st_size, 2*6*81*8)
