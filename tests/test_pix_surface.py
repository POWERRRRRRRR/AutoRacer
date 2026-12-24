"""Camera-driven road detail. No simulator or course assets required."""
import sys
import unittest


def setUpModule():
    global np, surface
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_surface as surface


class DetailTests(unittest.TestCase):
    def setUp(self):
        h,w = 256,128
        self.prior = np.full((h,w,3),120,'u1')
        self.support = np.ones((h,w),'u1')
        self.w = np.ones((2,h,w),'f')
        self.pattern = ((np.indices((h,w)).sum(0)%2)*2-1).astype('f')
        self.obs = self.pattern[None]*np.array([1.8,2.1],'f')[:,None,None]

    def test_requires_two_independently_observed_contrasts(self):
        result,_,_ = surface._add_detail(self.prior,self.support,self.w,self.obs)
        delta = result[:,:,1].astype('f')-self.prior[:,:,1]
        self.assertTrue((delta*self.pattern>0).all())
        opposite = self.obs.copy()
        opposite[1] *= -1.
        for test in (opposite,np.zeros_like(self.obs)):
            reject,_,_ = surface._add_detail(self.prior,self.support,self.w,test)
            np.testing.assert_array_equal(reject,self.prior)
        self.w[1] = 0
        reject,_,_ = surface._add_detail(self.prior,self.support,self.w,self.obs)
        np.testing.assert_array_equal(reject,self.prior)

    def test_paint_width_cracks_unsupported_and_dark(self):
        self.prior[:,42:48] = [210,195,92]
        self.prior[:,99:106] = 224
        self.prior[71:73] = 29
        self.prior[151:172] = 12
        self.support[120:145] = 0
        result,lock,_ = surface._add_detail(self.prior,self.support,self.w,self.obs)
        self.assertTrue(lock[:,42:48].all())
        self.assertTrue(lock[:,99:106].all())
        self.assertTrue(lock[71:73].all() and lock[151:172].all() and lock[120:145].all())
        np.testing.assert_array_equal(result[lock],self.prior[lock])
        stats = surface._assess_surface(self.prior,result,lock)
        self.assertGreater(stats[3],0)
        result[6,43] = 120
        with self.assertRaisesRegex(ValueError,'paint'):
            surface._assess_surface(self.prior,result,lock)

    def test_edge_budget_and_neighbourhood(self):
        self.prior[::4,:,0:3] += 8
        result,lock,_ = surface._add_detail(self.prior,self.support,self.w,self.obs*6)
        surface._assess_surface(self.prior,result,lock)
        result[120,16] = 149
        with self.assertRaisesRegex(ValueError,'edge'):
            surface._assess_surface(self.prior,result,lock)

    def test_uv_decision_does_not_depend_on_page_boundary(self):
        full,_,_ = surface._add_detail(self.prior,self.support,self.w,self.obs)
        for lo,hi in ((0,192),(64,256)):
            part,_,_ = surface._add_detail(self.prior[lo:hi],self.support[lo:hi],
                                          self.w[:,lo:hi],self.obs[:,lo:hi])
            np.testing.assert_array_equal(full[lo+64:hi-64],part[64:-64])

    def test_area_filter_cannot_fabricate_another_view(self):
        moments = np.concatenate([self.w,self.obs])
        moments[0,:,50:80] = 0
        moments[2,:,50:80] = 0
        w,detail = surface._area_detail(moments)
        self.assertEqual(np.count_nonzero(detail[0,:,50:80]),0)
        self.assertLess(abs(detail[1]).mean(),abs(self.obs[1]).mean())
        self.assertTrue(np.array_equal(w,moments[:2]))

    def test_broken_fields_are_rejected(self):
        bad = self.obs.copy()
        bad[0,1,1] = np.nan
        for test in (bad,self.obs[:1],self.obs[:,:,:64]):
            with self.assertRaises(ValueError):
                surface._add_detail(self.prior,self.support,self.w,test)
        with self.assertRaises(ValueError):
            surface._add_detail(self.prior,self.support,-self.w,self.obs)


class ContaminatedRoadTests(unittest.TestCase):
    def setUp(self):
        self.base=np.full((48,54,3),120,'u1')
        self.core=np.zeros(self.base.shape[:2],bool)
        self.core[20:27,24:30]=True
        self.base[self.core]=[215,172,124]
        self.lock=np.zeros_like(self.core)
        self.donors=[np.full_like(self.base,n) for n in (105,120,135)]

    def test_bidirectional_views_restore_local_detail_only(self):
        for donor in self.donors:
            donor[22,26]+=6
        self.base[:,34:38]=[225,210,100]
        self.lock[:,34:38]=True
        result=surface._restore_samples(self.base,self.core,self.donors,self.lock,[0,1,1])
        np.testing.assert_array_equal(result[22,26],[126]*3)
        np.testing.assert_array_equal(result[self.lock],self.base[self.lock])
        np.testing.assert_array_equal(result[:10],self.base[:10])
        np.testing.assert_array_equal(self.base[22,26],[215,172,124])

    def test_one_trip_and_disagreement_leave_paint_untouched(self):
        for views,passes in ((self.donors,[1,1,1]),(self.donors[:2],[0,1])):
            result=surface._restore_samples(self.base,self.core,views,self.lock,passes)
            np.testing.assert_array_equal(result,self.base)
        # The second pass agrees internally, but conflicts with the first.
        self.donors[0][self.core]=[240,190,100]
        result=surface._restore_samples(self.base,self.core,
                                        self.donors+[self.donors[2]],self.lock,[0,1,1,1])
        np.testing.assert_array_equal(result,self.base)

    def test_stripe_and_measured_colour_survive(self):
        for donor in self.donors:
            donor[self.core]=[227,213,102]
        result=surface._restore_samples(self.base,self.core,self.donors,self.lock,[1,1,0])
        np.testing.assert_array_equal(result,self.base)
        rgb=np.full((180,384,3),120,'u1')
        rgb[:,181:186]=[220,180,120]
        self.assertFalse(list(surface._corner_candidates(rgb)))
        rgb[40:48,75:81]=[220,180,120]
        self.assertEqual(len(list(surface._corner_candidates(rgb))),1)

    def test_unknown_camera_calibration_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'sensor layout'):
            surface.verify_corner_paint(None,{'names':['generic']},None,None,None,None)


if __name__ == '__main__':
    unittest.main()
