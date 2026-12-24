"""Road layer fitting contracts, without production survey data."""
import sys
import unittest


def setUpModule():
    global np, roadlayer
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove,path)
    import numpy as np
    from simulation.carmaker import pix_fit_roadlayer as roadlayer


class GeometryTests(unittest.TestCase):
    def test_split_quad_is_not_bilinear(self):
        road = np.array([[[0.,0.,0.],[1.,0.,0.]],[[0.,1.,0.],[1.,1.,1.]]])
        t = np.array([.2,.8])
        u = np.array([.3,.7])
        xyz = roadlayer._triangle(road,t,u)
        np.testing.assert_allclose(xyz[:,:,2],np.maximum(0.,t[:,None]+u-1.))
        np.testing.assert_allclose(xyz[:,:,0],np.tile(u,(2,1)))
        np.testing.assert_allclose(xyz[:,:,1],np.tile(t[:,None],(1,2)))

    def test_disjoint_images_and_sensor_ids(self):
        rows = np.zeros((36,6),'i8')
        rows[:,5] = np.arange(36)
        identity = rows[:,[0,5]]
        held = np.column_stack([np.full(251,3),np.arange(251)])
        sha = np.array([str(i) for i in range(36)])
        split = roadlayer._split(rows,sha,identity,held,set())
        self.assertEqual(np.bincount(split).tolist(),[16,16,4])
        for test in (sha[::-1].copy(),sha.copy()):
            test[1] = test[0]
            with self.assertRaises(ValueError):
                roadlayer._split(rows,test,identity,held,set())
        with self.assertRaises(ValueError):
            roadlayer._split(rows,sha,identity,held,{sha[2]})
        with self.assertRaises(ValueError):
            roadlayer._split(rows,sha,identity,held[:-1],set())
        held[0] = identity[1]
        with self.assertRaises(ValueError):
            roadlayer._split(rows,sha,identity,held,set())

    def test_rejects_unsupported_lamps_and_shadows(self):
        gray = np.full((64,64),128,'f')
        for value in (9,64,212,255):
            weight,_,_ = roadlayer._observe(np.full_like(gray,value),gray,np.ones_like(gray))
            self.assertFalse(weight.any())
        weight,_,_ = roadlayer._observe(gray,gray,np.zeros_like(gray))
        self.assertFalse(weight.any())


class FitTests(unittest.TestCase):
    def setUp(self):
        h,w = 640,96
        self.img = np.full((h,w,3),128,'u1')
        self.support = np.ones((h,w),'u1')
        self.observed = np.ones((2,2,h,w),'f')
        self.pattern = ((np.indices((h,w)).sum(0)%2)*2-1).astype('f')
        self.observed[:,1] = self.pattern*2.

    def combine(self,observed):
        return roadlayer._combine(self.img,self.support,observed,.95)

    def test_real_contrast_taper_and_paint_lock(self):
        self.img[262:306,24:40] = (236,236,236)
        self.img[310:354,24:40] = (160,145,53)
        self.support[282:333,46:55] = 0
        fit,lock = self.combine(self.observed)
        self.assertTrue(lock[262:306,24:40].all())
        self.assertTrue(lock[310:354,24:40].all())
        self.assertTrue(lock[282:333,46:55].all())
        np.testing.assert_array_equal(fit[lock],self.img[lock])
        np.testing.assert_array_equal(fit[:120],self.img[:120])
        np.testing.assert_array_equal(fit[-120:],self.img[-120:])
        delta = fit[:,:,1].astype('f')-self.img[:,:,1]
        self.assertTrue((delta*self.pattern)[266:360,72:88].min()>0.)
        self.assertLessEqual(float(np.abs(delta).max()),3.)
        roadlayer.surface._assess_surface(self.img,fit,lock)

    def test_no_change_on_single_source_or_disagreement(self):
        for channel,x in ((0,0.),(1,0.),(1,-1.)):
            test = self.observed.copy()
            test[1,channel] *= x
            for method in ('contrast','registered','native'):
                result,_ = roadlayer._combine(self.img,self.support,test,.95,method)
                np.testing.assert_array_equal(result,self.img)

    def test_registration_keeps_shared_detail_but_rejects_aliasing(self):
        result,_ = roadlayer._combine(self.img,self.support,self.observed,.95,'registered')
        np.testing.assert_array_equal(result,self.img)
        wave = np.sin(np.arange(640,dtype='f')[:,None]/6.)
        self.observed[:,1] = 3.2*wave
        self.support[:,32:57] = 0
        self.img[:,16:24] = (250,206,82)
        result,lock = roadlayer._combine(self.img,self.support,self.observed,.95,'registered')
        delta = result[:,:,1].astype('f')-self.img[:,:,1]
        self.assertGreater((delta*wave)[248:365,64:].mean(),.9)
        np.testing.assert_array_equal(result[lock],self.img[lock])
        np.testing.assert_array_equal(result[:,32:57],self.img[:,32:57])
        counts = roadlayer.surface._assess_surface(self.img,result,lock)
        self.assertEqual(counts[-1],counts[-2])

    def test_native_grid_preserves_unseen_pixels_and_sensor_flux(self):
        votes = np.zeros((3,2,8,12),'f')
        votes[:,0,::2,::2] = 4.
        votes[:,1,::2,::2] = 12.
        integrated = roadlayer._native_votes(votes)
        self.assertEqual(integrated.shape,(3,2,4,6))
        np.testing.assert_array_equal(integrated[:,0],1.)
        np.testing.assert_array_equal(integrated[:,1],3.)
        with self.assertRaises(ValueError):
            roadlayer._native_votes(votes[:,:,:-1])
        wave = np.sin(np.arange(640,dtype='f')[:,None]/4.)
        self.img[:] = np.rint(128+4.*wave[:,:,None]).astype('u1')
        self.observed[:,0] = 2.
        self.observed[:,1] = 8.*wave
        self.observed[:,:,:,45:55] = 0.
        result,lock = roadlayer._combine(self.img,self.support,self.observed,.95,'native')
        self.assertEqual(result.shape,self.img.shape)
        np.testing.assert_array_equal(result[:,45:55],self.img[:,45:55])
        self.assertGreater(np.count_nonzero(result!=self.img),1000)
        roadlayer.surface._assess_surface(self.img,result,lock)

    def test_rejects_extraneous_fold_and_bad_observations(self):
        with self.assertRaises(ValueError):
            self.combine(self.observed[[0,1,0]])
        for x in (float('nan'),-1.,float('inf')):
            self.observed[0,0,5,4] = x
            with self.assertRaises(ValueError):
                self.combine(self.observed)


if __name__=='__main__':
    unittest.main()
