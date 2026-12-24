"""Geometric contracts for the optional, offline TM99 planar bake."""
import sys
import unittest


def setUpModule():
    global np, pl
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_planes as pl


class PlanarLayer(unittest.TestCase):
    def setUp(self):
        self.s = np.arange(201)*.01
        zero = np.zeros_like(self.s)
        self.road = np.stack([np.column_stack([self.s, zero+y, zero]) for y in (-3, 3)], 1)

    @staticmethod
    def wall(y, step):
        x, z = np.mgrid[0:2:step, .1:1.1:step]
        return np.column_stack([x.ravel(), np.full(x.size, y), z.ravel(), x.ravel()]).astype('f')

    def test_survey_wall_excludes_ground(self):
        data = self.wall(3.2, .095)
        x = np.zeros((len(data), 12))
        x[:, :3] = data[:, :3]
        x[:, 4], x[:, 7], x[:, 9] = 1., .8, data[:, 3]
        p = pl.supports(x, self.s, self.road)
        self.assertGreater(len(p), 60)
        np.testing.assert_allclose(abs(p[:, 4]), 1.)
        x[:, 2] = 0.
        self.assertEqual(pl.supports(x, self.s, self.road).shape, (0, 6))

    def test_independent_planes_required(self):
        a, b = self.wall(3.12, .025), self.wall(3.14, .025)
        def run(passes):
            return pl.paired_supports(passes, 1., self.s, self.road)
        ok = run((a, b))
        self.assertGreater(len(ok), 30)
        np.testing.assert_allclose(ok[:, 1], 3.13, atol=1.e-5)
        self.assertEqual(len(run((a, self.wall(3.36, .025)))), 0)
        self.assertEqual(len(run((a, a[:0]))), 0)
        with self.assertRaises(ValueError):
            run((a,))

    @staticmethod
    def page():
        xyz = np.array([[0., 0., 1.], [3., 1., 1.]])
        field = pl.fit.seeds(xyz, np.full((2, 3), 120), np.array([[0., 1., 0.]]*2),
                             np.full(2, .045), 0., .25, .7)
        field[:, 15:24] = .02
        page = pl.fit.pack_mip(field)
        x, z = np.mgrid[-.06:.061:.012, .94:1.061:.012]
        rows = np.zeros((x.size, 14), 'f')
        rows[:, 0], rows[:, 1], rows[:, 2] = x.ravel(), .007, z.ravel()
        rows[:, 4], rows[:, 6:9], rows[:, 12], rows[:, 13] = 1., 120., .9, .016
        rows[:, 9:12] = x.reshape(-1, 1)*450
        return page, rows

    def test_split_conserves_local_appearance(self):
        page, rows = self.page()
        out, count = pl.split_page(page, rows)
        self.assertEqual((count, len(out)), (1, 5))
        np.testing.assert_array_equal(out[1], page[1])
        children = out[[0, 2, 3, 4]]
        np.testing.assert_array_equal(children[:, 23:], np.tile(page[0, 23:], (4, 1)))
        np.testing.assert_allclose(children[:, 20:23].mean(0), page[0, 20:23], atol=.5)
        self.assertGreater(np.ptp(children[:, 20]), 10)
        positions = children[:, :12].copy().view('<f4')
        self.assertLess(abs(positions[:, 1].mean()-.007), .002)
        np.testing.assert_allclose(positions[:, [0, 2]].mean(0), [0., 1.], atol=1.e-6)
        np.testing.assert_array_equal(children[:, 12:14], np.tile(page[0, 12:14]-8, (4, 1)))

    def test_one_sided_or_inconsistent_evidence_cannot_split(self):
        page, rows = self.page()
        for data in (rows[:0], rows[rows[:, 0]<-.02]):
            self.assertEqual(pl.split_page(page, data)[1], 0)
        rows[:, 3:6] = [1., 0., 0.]
        self.assertEqual(pl.split_page(page, rows)[1], 0)
        rows[0, 0] = np.nan
        with self.assertRaises(ValueError):
            pl.split_page(page, rows)

    def test_horizontal_and_vertical_tangent_frames(self):
        n = np.array([[0., 0., 1.], [0., 0., -1.], [0., 1., 0.], [1., 0., 0.]])
        a, b = pl.tangents(n)
        np.testing.assert_allclose(np.cross(a, b), n, atol=1.e-8)
        with self.assertRaises(ValueError):
            pl.tangents(np.zeros((1, 3)))
