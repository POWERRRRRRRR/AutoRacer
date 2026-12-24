"""CPU checks for the offline TM99 LiDAR video condition."""
import sys
import unittest


def setUpModule():
    global np, crafter
    if sys.flags.no_site:
        path = '/usr/lib/python3/dist-packages'
        if path not in sys.path:
            sys.path.append(path)
            unittest.addModuleCleanup(sys.path.remove, path)
    import numpy as np
    from simulation.carmaker import pix_fit_crafter as crafter


class CrafterTests(unittest.TestCase):
    def test_projection_principal_point_occlusion_and_unknown_depth(self):
        eye = np.array([45., 15., 8.])
        rot = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
        points = eye + np.array([[7., 0., 0.], [3., 0., 0.], [3., -1., 0.],
                                 [-1., 0., 0.], [120., 0., 0.]])
        ids, z = crafter._front(points,eye,rot,(12,12),(6.,6.,5.5,4.5),0)
        self.assertEqual(np.count_nonzero(z), 2)
        self.assertEqual(ids[4,5], 1)
        self.assertEqual(ids[4,7], 2)
        self.assertEqual(z[4,5], 3)
        self.assertTrue(np.all(ids[z==0] == -1))
        with self.assertRaises(ValueError):
            crafter._front(points,eye,-rot,(12,12),(6.,6.,5.5,4.5),0)

    def test_nearer_disk_is_a_blocker_even_without_colour(self):
        points = np.array([[0., 0., 8.], [.5, 0., 4.]])
        ids, z = crafter._front(points,np.zeros(3),np.eye(3),(9,9),(8.,8.,4.5,4.5),1)
        self.assertEqual(ids[4,4], 1)
        self.assertEqual(z[4,4], 4)
        self.assertEqual(z[4,3], 8)
        self.assertEqual(z[1,3], 0)

    def test_temporal_support_is_counted_per_view(self):
        frames = np.array([[[0,0],[0,-1]], [[1,1],[0,-1]]], np.int32)
        np.testing.assert_array_equal(crafter._consensus(frames,3), [2,1,0])
        with self.assertRaises(ValueError):
            crafter._consensus(frames,1)

    def test_no_correction_on_holes_or_conflicting_observations(self):
        frame = np.full((48,48,3),100,np.uint8)
        trust = np.zeros((48,48),'f')
        trust[5:40,5:40] = 1.
        lidar = frame.copy()
        lidar[15:28,15:28] = 135
        result = crafter._condition(frame,lidar,trust)
        self.assertTrue(np.all(result[trust==0] == frame[trust==0]))
        self.assertGreater(int(result[20,20,0]),100)
        self.assertLessEqual(int(result.max()),122)
        np.testing.assert_array_equal(crafter._condition(frame,np.zeros_like(frame),trust),frame)
        with self.assertRaises(ValueError):
            crafter._condition(frame,lidar,trust*2)

    def test_clip_integrity(self):
        ids = (np.arange(4)[:,None]*30+np.arange(25)).ravel()
        poses = dict(s=np.arange(120),time=np.arange(120)*.1)
        drive = np.broadcast_to(np.uint8(0), (100,600,960,3))
        crafter._validate_frames(ids,poses,drive)
        with self.assertRaises(ValueError):
            crafter._validate_frames(ids[::-1],poses,drive)
        with self.assertRaises(ValueError):
            crafter._validate_frames(np.tile(ids[:25],4),poses,drive)
        poses['time'][12] += .5
        with self.assertRaises(ValueError):
            crafter._validate_frames(ids,poses,drive)
