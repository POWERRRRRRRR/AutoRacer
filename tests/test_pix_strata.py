"""Geometry/visibility contracts for research-only high-resolution texture pages."""
import json
import os
from pathlib import Path
import sys
import unittest


def setUpModule():
    global np,s
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove,path)
    import numpy as np
    from simulation.carmaker import pix_fit_strata as s


class Strata(unittest.TestCase):
    def test_exposure_rejects_dark_layer_preserves_supported_rock(self):
        base = np.full((32,64,3),148,'u1')
        measured = base.astype('f')
        measured[:,:32] -= 78.
        measured[:,32:] += 8.
        prior = np.zeros((32,64),'f')
        prior[:8] = 1.
        weight = s.exposure_weight(prior,measured,base)
        self.assertEqual(float(weight[10:,:24].max()),0.)
        self.assertEqual(float(weight[:8].min()),1.)
        self.assertEqual(float(weight[:,40:].min()),1.)
        with self.assertRaises(ValueError):
            s.exposure_weight(prior,measured,base[1:])

    def test_depth_jump_or_missing_pixel_must_break_faces(self):
        z = np.full((20,24),5.,'f')
        z[:,12:] = 10.
        mask = np.ones_like(z,bool)
        mask[7:10] = False
        p,f = s._mesh(z,mask,np.array([3.,-1.,0.]),np.eye(3),1)
        self.assertGreater(len(f),150)
        self.assertTrue((np.ptp(p[f,2],axis=1)==0.).all())
        self.assertTrue((np.ptp(p[f,4],axis=1)<.06).all())
        fx,fy,cx,cy = s.LENS
        np.testing.assert_allclose((p[:,0]-3.)*fx/p[:,2]+cx,p[:,3]*24,atol=.0003)
        with self.assertRaises(ValueError):
            s._mesh(z*np.nan,mask,np.zeros(3),np.eye(3),1)

    def test_sky_rotation_and_parallax(self):
        z = np.full((6,8),10.,'f')
        sky = np.zeros_like(z,bool)
        sky[:3] = True
        r=np.eye(3,dtype='f')
        uv,_ = s._project(z,np.zeros(3,'f'),r,np.array([1.,0.,0.],'f'),r,sky)
        yy,xx=np.indices(z.shape)
        np.testing.assert_allclose(uv[:,:,1],yy,atol=.0001)
        np.testing.assert_allclose(uv[:3,:,0],xx[:3],atol=.0001)
        np.testing.assert_allclose(uv[3:,:,0],xx[3:]-s.LENS[0]*.1,atol=.0001)

    def test_intervening_foreground_and_class_change_reject_transfer(self):
        z = np.full((16,16),9.,'f')
        kind = np.zeros_like(z,'i1')
        xy = np.indices(z.shape,'f')[::-1].transpose(1,2,0).copy()
        other = z.copy()
        other[:4] = 4.
        a = kind.copy()
        a[:,8:] = 1
        ok = s._agree(z,kind,other,a,xy,z)
        self.assertEqual(int(ok.sum()),12*8)
        self.assertTrue(ok[4:,:8].all())

    def test_roads_stay_protected_and_unknown_is_not_sky(self):
        labels = np.zeros((32,32),'u1')
        z = np.zeros_like(labels,'f')
        labels[8:16] = 2
        z[8:16] = 6.
        z[16:] = np.inf
        labels[16:] = 4
        probes = np.zeros(z.shape+(6,),'u1')
        probes[:,12:18,5] = 4
        depth,kind,_ = s._geometry(z,labels,labels,probes)
        self.assertTrue((depth[:,12:18]==0).all())
        self.assertTrue((kind[:8]==-1).all())
        self.assertEqual(kind[25,6],2)
        self.assertEqual(kind[11,6],0)
        self.assertTrue(np.isfinite(depth).all())

    def test_open_mesh_edge_fades_in_uv_space(self):
        z = np.full((120,160),9.,'f')
        z[:,80:] = 18.
        kind = np.zeros_like(z,'i1')
        q = np.ones_like(z)
        rgb = np.full((240,320,3),148,'u1')
        vertices,faces,rgba=s._page(z,kind,q,0,q*3,np.zeros(3),np.eye(3),rgb,1.,2)
        self.assertLess(rgba[120,160,3],65)
        self.assertGreater(rgba[120,100,3],250)
        self.assertTrue((np.ptp(vertices[faces,2],axis=1)==0).all())

    def test_gap_repair_is_local_and_respects_ground(self):
        z = np.full((90,100),6.,'f')
        kind = np.zeros(z.shape,'i1')
        for p in [(16,17),(60,60),(slice(32,54),slice(32,54))]:
            z[p],kind[p] = 0.,-1
        blocked = np.zeros(z.shape+(6,),'u1')
        blocked[60,60,5] = 2
        result,k,_ = s._regularise((z,kind,np.ones_like(z)),blocked)
        self.assertAlmostEqual(result[16,17],6.,places=4)
        self.assertEqual(k[60,60],-1)
        self.assertEqual(k[43,43],-1)
        self.assertEqual(z[16,17],0.)

    def test_oblique_transfer_obeys_local_banked_road(self):
        from scipy.spatial import cKDTree
        z = np.full((420,576),6.,'f')
        kind = np.zeros(z.shape,'i1')
        road = np.array([[[5.,-7.,100.],[5.,7.,100.3]],
                         [[6.,-7.,100.],[6.,7.,100.3]]])
        rot = np.array([[0.,-1.,0.],[0.,0.,-1.],[1.,0.,0.]])
        q = s.transfer_support(z,kind,np.array([0.,0.,101.5]),rot,road,
                               cKDTree(road.mean(1)))
        self.assertLess(q[240,288],.01)
        self.assertGreater(q[105,288],.95)

    @unittest.skipUnless(os.environ.get('TM99_COURSE_WORK'),'requires offline full world')
    def test_surface_manifest_never_takes_route_index_or_remote_content(self):
        m = json.loads((Path(os.environ['TM99_COURSE_WORK'])/'refine/work/atlas.json').read_text())
        row = dict(name='u0000',vertices=15,indices=24,origin=[0.,0.,9.],
                   radius=12.,kind=0,sha='a'*64)
        s.fields.world.fit._validate_world(dict(m,relief=[row]))
        s.fields.world.fit._validate_world(dict(m,relief=[dict(row,kind=3)]))
        layered = [dict(row,name=f'u{i:04d}',kind=k) for i,k in enumerate((3,5,4))]
        s.fields.world.fit._validate_world(dict(m,relief=layered))
        for broken in ([dict(row,kind=5)],layered[:1]+[dict(layered[1],kind=4)],
                       layered+[dict(row,name='u0003',kind=6)]):
            with self.assertRaises(ValueError):
                s.fields.world.fit._validate_world(dict(m,relief=broken))
        for error in (dict(frame=100),dict(url='https://example.invalid'),
                      dict(name='../out'),dict(indices=8),dict(radius=np.nan),
                      dict(origin=[1,2]),dict(sha='0'),dict(kind=4)):
            with self.assertRaises(ValueError):
                s.fields.world.fit._validate_world(dict(m,relief=[dict(row,**error)]))
