"""Metric reconstruction, production/evaluation separation and UV invariants."""
import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest


def setUpModule():
    global np, ribbon
    path = '/usr/lib/python3/dist-packages'
    if sys.flags.no_site and path not in sys.path:
        sys.path.append(path)
        unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_ribbon as ribbon


class Survey(unittest.TestCase):
    def test_confidence_only_reduces_unreliable_material(self):
        w=(.17,.36)
        dense=np.full((17,17),237,'u1')
        thin=np.zeros_like(dense)
        thin[8,8]=237
        for k in (3,4,5):
            out=ribbon._material_opacity(thin,k,w)
            self.assertEqual(np.count_nonzero(out),1)
            self.assertTrue((out<=thin).all())
            self.assertLess(out[8,8],ribbon._material_opacity(dense,k,w)[8,8])
        for k,weight in [(2,w),(1,w),(3,(.9,.2)),(3,(.5,-.2)),(5,(0,0))]:
            with self.assertRaises(ValueError):
                ribbon._material_opacity(thin,k,weight)
        with self.assertRaises(ValueError):
            ribbon._material_opacity(np.zeros_like(thin),3,w)

    def test_material_packing_preserves_colour_and_geometry(self):
        import cv2
        from simulation.carmaker import pix_fit_world as world
        a=np.random.default_rng(0).integers(0,256,(32,16,4),'u1')
        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            ok,png=cv2.imencode('.png',a)
            self.assertTrue(ok)
            world._emit(root,'u0001',b'preserve geometry and UV',png)
            path=root/'u0001.js'
            data=ribbon._weight_material(path.read_bytes(),4,(.17,.36))
            path.write_bytes(data)
            geo,raw=world._asset(root,dict(name='u0001',sha=hashlib.sha256(data).hexdigest()))
            self.assertEqual(geo,b'preserve geometry and UV')
            b=cv2.imdecode(np.frombuffer(raw,'u1'),cv2.IMREAD_UNCHANGED)
            np.testing.assert_array_equal(b[:,:,:3],a[:,:,:3])
            self.assertTrue((b[:,:,3]<=a[:,:,3]).all())
            self.assertTrue((b[:,:,3]<a[:,:,3]).any())
            with self.assertRaises(ValueError):
                ribbon._weight_material(b'corrupt',4,(.17,.36))

    def test_independent_ranges_agree_or_break(self):
        a = np.full((7, 9, 2), [4., 3.], 'f')
        b = a.copy()
        b[..., 0] += .08
        z, q, repair = ribbon.reconcile(a, b)
        np.testing.assert_allclose(z, 4.04, atol=.00001)
        self.assertTrue((q > 0).all())
        self.assertFalse(repair.any())
        b[..., 0] += 2
        z, q, _ = ribbon.reconcile(a, b)
        self.assertFalse(z.any() or q.any())
        b[2, 3, 0] = np.nan
        with self.assertRaises(ValueError):
            ribbon.reconcile(a, b)

    def test_survey_end_is_preserved(self):
        route = np.zeros((42663, 10))
        route[:, 0] = route[:, 1] = np.linspace(0., 10658.06478, len(route))
        route[:, 4] = 1.
        s = ribbon.section(route)
        self.assertEqual(len(s), ribbon.WIDTH)
        self.assertEqual(s[-1, 0], route[-1, 0])
        self.assertTrue((np.diff(s[:, 0]) > 0).all())
        with self.assertRaises(ValueError):
            ribbon.section(route * (np.arange(10) != 4))
        route[1, 0] = 0.
        with self.assertRaises(ValueError):
            ribbon.section(route)

    def test_reference_image_cannot_enter_production(self):
        with TemporaryDirectory() as temp:
            p = Path(temp)
            (p/'0.jpg').write_bytes(b'input')
            (p/'ids.json').write_text(json.dumps({'0': hashlib.sha1(b'input').hexdigest()}))
            atlas = dict(row=np.arange(6)[None], poses=np.zeros((1, 17)))
            def load(excluded):
                return ribbon.production(atlas, p, np.ones(1), np.array([excluded]))
            self.assertIs(load([0, 6]), atlas['poses'])
            with self.assertRaises(ValueError):
                load([0, 5])
            (p/'0.jpg').write_bytes(b'changed')
            with self.assertRaises(ValueError):
                load([0, 6])

    def test_completion_cannot_overwrite_known_or_unsupported_surface(self):
        rgba = np.full((160, 160, 4), [80, 120, 150, 235], 'u1')
        rgba[10:14, 10:14] = 0
        rgba[60:130, 60:130] = 0
        geometry = np.ones(rgba.shape[:2], bool)
        geometry[11, 12] = False
        geometry[0] = False
        pred = np.full((80, 80, 3), 240, 'u1')
        out, label = ribbon.fill_material(rgba, pred, geometry)
        known = geometry & (rgba[..., 3] > 0)
        np.testing.assert_array_equal(out[known], rgba[known])
        self.assertTrue((label[known] == 1).all())
        self.assertEqual(label[12, 11], 2)
        self.assertEqual(label[95, 95], 0)
        self.assertFalse(out[~geometry].any() or label[~geometry].any())
        with self.assertRaises(ValueError):
            ribbon.fill_material(rgba, pred[:-1], geometry)

    def test_discontinuity_and_gutter(self):
        y, x = np.indices((3, 6))
        xyz = np.stack([x/8., y/8., (x >= 3)*2.], axis=-1)
        q = np.ones(x.shape)
        valid = ribbon.triangulate(xyz, q)
        np.testing.assert_array_equal(valid, np.tile([1, 1, 0, 1, 1], (2, 1)))
        q[1, 1] = 0
        self.assertFalse(ribbon.triangulate(xyz, q)[:, :2].any())
        tex = np.zeros((12, 38, 4), 'u1')
        v, f, _ = ribbon.indexed_patch(xyz, valid, tex, 4)
        self.assertEqual(len(v), 18)
        self.assertEqual(len(f), 16)
        self.assertFalse(np.ptp(v[f, 2], axis=1).any())
        np.testing.assert_allclose([v[:, 3].min(), v[:, 3].max()], [4/38, 34/38])
        self.assertIsNone(ribbon.indexed_patch(xyz, ~np.ones_like(valid), tex, 4))
        with self.assertRaises(ValueError):
            ribbon.indexed_patch(xyz, valid, tex, 0)

    def test_adjacent_tiles_share_world_coordinates_and_uv_samples(self):
        def strip(start, value):
            x = np.zeros((3, 7, 3), 'f')
            x[..., 0] = np.arange(start, start + 7)/8
            return x, np.full((12, 36, 4), value, 'u1')
        a, b, c = strip(0, 13), strip(6, 79), strip(12, 239)
        merged = ribbon.padded_texture(b, a, c)
        np.testing.assert_array_equal(merged[:, :24], a[1][:, -24:])
        np.testing.assert_array_equal(merged[:, -24:], c[1][:, :24])
        np.testing.assert_array_equal(merged[:, 24:-24], b[1])
        self.assertFalse(ribbon.padded_texture(a, None, b)[:, :24].any())
        c[0][1, 0, 1] += .001
        with self.assertRaises(ValueError):
            ribbon.padded_texture(b, a, c)

    def test_secondary_depth_requires_four_identical_supported_vertices(self):
        y,x=np.indices((2,5))
        xyz=np.stack([x/8.,y/8.,np.full_like(y,4)],2)
        source=xyz.copy()
        front=xyz.copy()
        front[:,:,2]-=.50
        faces=np.ones((1,4),bool)
        support=np.ones_like(y,bool)
        rgba=np.full((6,24,4),179,'u1')
        def select():
            return ribbon.supported_rear(xyz,faces,rgba,source,front,support)
        self.assertTrue(select()[0].all())
        source[1,1,2]+=.001
        front[0,4,2]=xyz[0,4,2]-.06
        keep,im=select()
        np.testing.assert_array_equal(keep,[[False,False,True,False]])
        self.assertFalse(im[:,:12].any() or im[:,18:].any())
        np.testing.assert_array_equal(im[:,12:18],rgba[:,12:18])
        support[1,2]=False
        self.assertFalse(select()[0].any())
        self.assertTrue((rgba==179).all())

    def test_reject_missing_or_mismatched_pages_before_export(self):
        with TemporaryDirectory() as temp:
            p = Path(temp)
            (p/'atlas.json').write_text('{}')
            (p/'pages.json').write_text(json.dumps({'relief': [
                {'kind': k, 'name': 'u0000', 'sha': '0'*64} for k in (1, 2)]}))
            tiles = p/'tiles'
            tiles.mkdir()
            (tiles/'u0000.js').write_text('tileAsset("u0000",[])')
            rows = [{'side': j%2, 'j': j, 'asset': {'kind': 3}}
                    for j in range(2*ribbon.WINDOWS)]
            (p/'records.json').write_text(json.dumps(rows))
            with self.assertRaisesRegex(ValueError, 'checksum'):
                ribbon.compose(p, p, p, tiles)
            for j in (20, 21):
                rows[j]['asset'] = None
            (p/'records.json').write_text(json.dumps(rows))
            with self.assertRaisesRegex(ValueError, 'incomplete'):
                ribbon.compose(p, p, p, tiles)
