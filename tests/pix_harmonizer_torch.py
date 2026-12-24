"""Numerical integration checks for the offline B1 environment with PyTorch installed.

Run with python -m unittest tests.test_pix_harmonizer tests.pix_harmonizer_torch
"""
import unittest

import numpy as np
import torch
from simulation.carmaker import pix_fit_harmonizer as h


class HarmonizerTensorTests(unittest.TestCase):
    def test_normalization_matches_numeric_reference(self):
        lib = h._operator(torch)
        x = torch.linspace(-2, 3, 4*128).view(4, 128).bfloat16()
        w = torch.linspace(-.3, 1., 128).bfloat16()
        x[0] = 0
        for centered in (True, False):
            ref = x.double()/(x.double().square().mean(-1, keepdim=True)+1e-6).sqrt()
            ref *= w.double()+float(centered)
            y = torch.ops.tex_ts.rmsnorm_fwd_inf_ts(x, w, 1e-6, 0, centered)
            self.assertEqual(y.dtype, x.dtype)
            torch.testing.assert_close(y.float(), ref.bfloat16().float(), atol=1e-5, rtol=.008)
        del lib

    def test_native_frame_padding_crop_and_failures(self):
        image = np.random.default_rng(19).integers(0, 256, (37, 67, 3), dtype=np.uint8)

        def identity(x):
            self.assertEqual(tuple(x.shape), (1, 3, 1, 48, 80))
            self.assertEqual(x.dtype, torch.bfloat16)
            self.assertTrue(torch.equal(x[..., 0], x[..., 6]))
            return x

        out = h._forward(torch, identity, image, device='cpu')
        self.assertEqual(image.shape, out.shape)
        self.assertEqual(out.dtype, np.uint8)
        np.testing.assert_allclose(out, image, atol=1, rtol=0)
        for invalid in (lambda x: x[:, :, 0], lambda x: x*float('nan')):
            with self.assertRaisesRegex(ValueError, 'shape or values'):
                h._forward(torch, invalid, image, device='cpu')


if __name__ == '__main__':
    unittest.main()
