"""Small synthetic visibility tests. No Torch, model weights or GPU required."""
import sys
import unittest


def setUpModule():
    global np, mv
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove,path)
    import numpy as np
    from simulation.carmaker import pix_fit_multiview as mv


class Correspondence(unittest.TestCase):
    def setUp(self):
        self.spans = np.array([[0,800,0],[800,900,1],[900,1024,2],
                               [1024,1200,3],[1200,1300,4],[1300,1400,5]],'i4')

    def test_surface_identity_beats_screen_position(self):
        q = np.arange(512,dtype='u4').reshape(16,32)+1
        a = mv.incidence(q[None],self.spans)
        b = mv.incidence(np.roll(q,16,axis=1)[None],self.spans)
        i,j,w = mv.mutual(a,b)
        np.testing.assert_array_equal(i,[0,1])
        np.testing.assert_array_equal(j,[1,0])
        np.testing.assert_allclose(w,1.,atol=1.e-6)

    def test_sky_road_and_unrelated_cameras_cannot_transfer(self):
        q = np.arange(512,dtype='u4').reshape(1,16,32)+1
        a = mv.incidence(q,self.spans)
        for unrelated in (q+512,q+mv.fields.ROAD,np.ones_like(q),
                          np.zeros_like(q), q%100+1201,q%100+1301):
            b = mv.incidence(unrelated,self.spans)
            self.assertEqual(len(mv.mutual(a,b)[0]),0)
        with self.assertRaises(ValueError):
            mv.incidence(q+1400,self.spans)

    def test_reciprocal_assignment_keeps_only_one_vote(self):
        q = np.arange(256,dtype='u4').reshape(1,16,16)+1
        a = mv.incidence(q,self.spans)
        b = mv.incidence(np.tile(q,(1,1,2)),self.spans)
        self.assertEqual(len(mv.mutual(a,b)[0]),1)

    def test_protected_and_ambiguous_rays(self):
        a = np.ones((12,1,4),'u4')
        a[0,0,1] = mv.fields.ROAD+1
        a[:7,0,2] = 2
        a[:6,0,3] = 0
        table = np.array([0,9,0],'i4')
        _,pixels,rows = mv._observations(0,a[:3],a[3:],table)
        np.testing.assert_array_equal(pixels,[0,3])
        self.assertEqual(int(rows[1].sum()),54)
        with self.assertRaises(ValueError):
            mv._observations(0,a[:3],a[4:],table)

    def test_endpoints_and_exclusions(self):
        k = np.array([0,1,800,801,1024,1025,1301,mv.fields.ROAD+10],'u4')
        np.testing.assert_array_equal(mv._levels(self.spans,k),[-1,0,0,1,2,3,5,-1])
        self.spans[1,0] += 1
        with self.assertRaises(ValueError):
            mv._levels(self.spans,k)

    def test_no_synthetic_texture_from_a_constant_colour_shift(self):
        rgb = np.full((32,16,3),112,'u1')
        residual = mv._colour_targets(rgb,rgb+27,detail=2.,tone=0.)
        np.testing.assert_allclose(residual,0.,atol=1.e-4)
        with self.assertRaises(ValueError):
            mv._colour_targets(rgb,rgb,detail=np.nan)

    def test_oblique_projection_rejects_occluded_and_behind_camera(self):
        R = np.array([[0,1,0],[0,0,-1],[-1,0,0]],float)
        eye = np.array([10.,42.,-16.])
        depth = np.zeros((600,960))
        depth[321,543] = 8.
        z = np.array([8.,13.,-8.,8.])
        pts = mv._xyz(np.array([543,543,543,-2]),np.full(4,321),z,eye,R)
        j,v,u = mv._sample(pts,eye,R,depth)
        np.testing.assert_array_equal(j,[0])
        np.testing.assert_array_equal(v,[321])
        np.testing.assert_array_equal(u,[543])
        depth[321,543] = np.nan
        self.assertEqual(len(mv._sample(pts,eye,R,depth)[0]),0)

    def test_one_owner_per_world_cell(self):
        xyz = np.array([[0.,0.,0.],[.002,0.,0.],[0.,0.,.08]])
        confidence = np.array([.1,.7,.6])
        np.testing.assert_array_equal(mv._unique_cell(xyz,confidence,.03),[1,2])
        confidence[0] = np.inf
        with self.assertRaises(ValueError):
            mv._unique_cell(xyz,confidence,.03)

    def test_page_overlap_gets_identical_surface_data(self):
        manifest = dict(anchors=[[[0,0,0]],[[48,0,0]],[[177,0,0]]])
        samples = np.array([[4,2,1,121,90,173,0.,0.,1.,.72,8.,150.]])
        pages = dict(mv.pack_layer(samples,manifest))
        self.assertEqual(sorted(pages),[0,1])
        self.assertEqual(pages[0].nbytes,32)
        np.testing.assert_array_equal(pages[0],pages[1])
        for column,bad in ((9,1.2),(10,0.),(0,np.nan)):
            invalid = samples.copy()
            invalid[0,column] = bad
            with self.assertRaises(ValueError):
                list(mv.pack_layer(invalid,manifest))
