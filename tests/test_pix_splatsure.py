"""CPU contracts for preparing selective super-resolution guidance."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest


def setUpModule():
    global np, sr
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove,path)
    import numpy as np
    from simulation.carmaker import pix_fit_splatsure as sr


class TestSplatsure(unittest.TestCase):
    def test_radius_extrema_ignore_occluded_and_unseen_splats(self):
        class Renderer:
            n = 5
            @staticmethod
            def render(i,w,h):
                assert (w,h)==(384,280)
                radii = [[1,4,6,2,0],[1,4,5,4,0],[1,5,8,0,0],[10,5,6,1,0]]
                visible = [[1,1,0,1,1],[1,1,0,1,1],[1,1,1,1,1],[0,1,1,0,1]]
                return np.array(radii[i],'f'),np.array(visible[i],'f')
        confidence,owner,hits = sr._sampling(Renderer(),range(4))
        np.testing.assert_array_equal(hits,[3,4,2,2,0])
        np.testing.assert_array_equal(owner,[0,2,2,1,-1])
        expected = [1/(1+np.exp(2)),1/(1+np.exp(-3)),0,0,0]
        np.testing.assert_allclose(confidence,expected,atol=1.e-6)
        self.assertFalse(sr._feature(confidence,owner)[:,1].any())
        np.testing.assert_array_equal(sr._feature(confidence,owner,2)[:,1],[0,1,1,0,0])

    def test_owner_bonus_and_low_contrast_normalization(self):
        a = np.zeros((3,1,3),'f')
        a[0,0] = [0,.99,.99]
        a[1,0] = [0,0,.96]
        np.testing.assert_allclose(sr._weight(a),[[1.,.01,.97]],atol=1.e-6)
        a[0,0] = [.2,.5,.8]
        a[1] = 0.
        np.testing.assert_allclose(sr._weight(a),[[1.,.5,0.]],atol=2.e-6)
        a[0] = 1.
        np.testing.assert_array_equal(sr._weight(a),np.zeros((1,3)))

    def test_reserved_inputs_never_contribute(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)
            np.savez(p/'atlas.npz',poses=np.zeros((1,17)),row=[[2,1,0,0,0,12]])
            np.save(p/'s.npy',[42.])
            np.save(p/'e.npy',[[2,12]])
            with self.assertRaisesRegex(ValueError,'leakage'):
                sr._training(p,p/'s.npy',p/'e.npy')

    def test_rgb_exposure_and_zero_importance_are_preserved(self):
        x = np.full((32,32,3),95,'u1')
        y = np.full((64,64,3),111,'u1')
        w = np.ones((32,32),'f')
        np.testing.assert_array_equal(sr.target(x,y,w),x)
        y[:,::4] = 245
        w[:,:16] = 0
        result = sr.target(x,y,w)
        np.testing.assert_array_equal(result[:,:16],x[:,:16])
        self.assertGreater(float(result[:,16:].std()),5.)
        self.assertLessEqual(np.max(abs(result.astype('f')-x)),32.)
        for bad in (w-.1,w+1.,w*np.nan,w[1:]):
            with self.assertRaises(ValueError):
                sr.target(x,y,bad)

    def test_direct_prior_is_independent_of_weight_at_both_resolutions(self):
        rng = np.random.default_rng(11)
        x = rng.integers(20,210,(40,60,3),dtype='u1')
        y = rng.integers(20,210,(80,120,3),dtype='u1')
        w = np.ones((40,60),'f')
        for scale in (1,2):
            a,b,c,d = sr._variants(x,y,w,scale)
            e,f,g,h = sr._variants(x,y,w*0,scale)
            self.assertEqual(a.shape,(40*scale,60*scale,3))
            np.testing.assert_array_equal(a,e)
            np.testing.assert_array_equal(b,f)
            np.testing.assert_array_equal(c,g)
            np.testing.assert_array_equal(c,d)
            np.testing.assert_array_equal(a,h)
            self.assertFalse(np.array_equal(a,d))
        np.testing.assert_array_equal(b,y)

    def test_scores_detect_signal_inversion_at_equal_detail_energy(self):
        x = np.zeros((32,32,3),'u1')
        x[:,16:] = 255
        same,opposite = sr._photo_scores((x,255-x),x)
        np.testing.assert_allclose(same,[0.,1.,1.,1.],atol=1.e-6)
        np.testing.assert_allclose(opposite,[255.,-1.,1.,-1.],atol=1.e-6)


if __name__=='__main__':
    unittest.main()
