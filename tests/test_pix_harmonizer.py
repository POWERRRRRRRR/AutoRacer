"""Offline Harmonizer transport and operator contracts. Tensor checks run in pix_harmonizer_torch."""

import sys
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path


def setUpModule():
    global np, h
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_harmonizer as h


class HarmonizerTests(unittest.TestCase):
    def test_invalid_inputs_fail_before_model_loading(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            source, output, order = [root/f'{name}.npy' for name in ('input', 'out', 'ids')]
            rgb = np.zeros((2, 32, 48, 3), dtype=np.uint8)
            for invalid in (rgb[0], rgb[:0], rgb.astype(float), rgb[..., :1]):
                np.save(source, invalid)
                with self.assertRaisesRegex(ValueError, 'RGB'):
                    h._inputs(source, None)
            np.save(source, rgb)
            for ids in ([42], [99, 42], [1, 1], [1., 2.], [-1, 2]):
                np.save(order, ids)
                with self.assertRaisesRegex(ValueError, 'frame'):
                    h._inputs(source, order)
            np.save(order, [42, 57])
            np.testing.assert_array_equal(h._inputs(source, order), rgb)
            with self.assertRaisesRegex(ValueError, 'export'):
                h.enhance(source, source, output)
            self.assertFalse(output.exists())
            output.write_bytes(b'previous')
            with self.assertRaises(FileExistsError):
                h.enhance(source, source, output)
            self.assertEqual(output.read_bytes(), b'previous')

    def test_original_grid(self):
        self.assertEqual(h._padding(600), (4, 4))
        for n in (960, 1920, 1200, 576):
            self.assertEqual(h._padding(n), (0, 0))
        for n in range(16, 256):
            before, after = h._padding(n)
            self.assertEqual((n+before+after) % 16, 0)
            self.assertLess(before+after, 16)

    def test_missing_tensor_runtime_never_creates_images(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            model, source, output = (root/name for name in ('model', 'input.npy', 'out.npy'))
            model.write_bytes(b'fixture')
            np.save(source, np.zeros((1, 16, 16, 3), dtype=np.uint8))
            with patch.object(h, 'MODEL_SHA256', h.digest(model)), patch.dict(sys.modules, torch=None):
                with self.assertRaises(ModuleNotFoundError):
                    h.enhance(model, source, output)
            self.assertEqual(set(root.iterdir()), {model, source})


if __name__ == '__main__':
    unittest.main()
