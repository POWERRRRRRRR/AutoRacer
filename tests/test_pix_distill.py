"""Colour-only fitting and isolation of views used to check it."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest


def setUpModule():
    global np, d
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_distill as d


class Distill(unittest.TestCase):
    def test_split_excludes_centers_and_interleaves_whole_clips(self):
        indices = np.arange(100).reshape(4,25)+np.arange(4)[:,None]*70
        train,test = d.portions(indices.ravel())
        self.assertEqual((len(train),len(test)),(64,36))
        self.assertFalse(set(train) & set(test))
        self.assertTrue({12,37,62,87} <= set(test))
        for bad in [indices[:-1].ravel(), indices.ravel()[::-1], np.zeros(100,int), np.arange(100.)]:
            with self.assertRaises(ValueError):
                d.portions(bad)

    def test_conflicting_single_and_sky_do_not_write(self):
        labels = np.array([0,4,7,9,d.ROAD+12],np.uint32)
        ix = np.array([0,0,1,1,2,2,3,4,4])
        values = np.full((len(ix),3),200,'f')
        values[4]*=-1
        keys,rgb = d._solve(labels,ix,np.bincount(ix),values)
        np.testing.assert_array_equal(keys,labels[[1,4]])
        self.assertTrue(((rgb>0)&(rgb<=24)).all())
        values[1,1] = np.nan
        with self.assertRaises(ValueError):
            d._solve(labels,ix,np.bincount(ix),values)

    def test_surface_edit_cannot_touch_xyz_or_opacity(self):
        src = np.full((4,32),128,'u1')
        before = src.copy()
        d._add(src[:,20:23],np.array([0,3]),np.array([[1,2,-1],[-2,3,4]]))
        np.testing.assert_array_equal(src[0,20:23],[129,130,127])
        np.testing.assert_array_equal(src[3,20:23],[126,131,132])
        np.testing.assert_array_equal(src[:,:20],before[:,:20])
        np.testing.assert_array_equal(src[:,23:],before[:,23:])
        with self.assertRaises(ValueError):
            d._add(src[:,20:23],np.array([4]),np.zeros((1,3)))

    def test_distinguish_texture_and_splat_pages(self):
        spec = dict(fields=[dict(n=2),dict(n=3)],roads=[{},{}])
        def check(path,ids):
            np.savez(path,keys=np.array(ids,'u4'),rgb=np.zeros((len(ids),3),'i1'),scene=d.FROZEN)
            return list(d.patches(path,spec))
        with TemporaryDirectory() as temp:
            f=Path(temp)/'updates.npz'
            parts = check(f,[2,3,d.ROAD+5,d.ROAD+d.PAGE])
            self.assertEqual([(k,i,idx.tolist()) for k,i,idx,_ in parts],
                             [('fields',0,[1]),('fields',1,[2]),('roads',0,[5]),('roads',1,[0])])
            for ids in [[0],[1,1],[6],[d.ROAD+2*d.PAGE],[3,2]]:
                with self.assertRaises(ValueError):
                    check(f,ids)
            with self.assertRaises(ValueError):
                d.comparison(Path(temp),np.arange(100),dict(s=np.arange(120)),dict(s=np.arange(62)))


if __name__=='__main__':
    unittest.main()
