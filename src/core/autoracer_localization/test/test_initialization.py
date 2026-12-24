from types import SimpleNamespace as Record

from autoracer_localization.initialization import validate_gnss_pose, validate_solution


def test_pose_age_covariance_and_frame():
    stamp = Record(sec=10, nanosec=0)
    pose = Record(position=Record(x=1., y=0., z=0.), orientation=Record(x=0., y=0., z=0., w=1.))
    msg = Record(header=Record(frame_id="map", stamp=stamp),
                 pose=Record(pose=pose, covariance=[0.] * 36))

    def accepted(now):
        return validate_gnss_pose(msg, now, .16, .20, 2.)["accepted"]

    assert accepted(10.1)
    assert not any(accepted(t) for t in (9.9, 10.17, float("nan")))
    msg.pose.covariance[7] = .05
    assert not accepted(10.)
    msg.pose.covariance[7] = 0.
    pose.orientation.w = .5
    assert not accepted(10.)
    pose.orientation.w = 1.
    msg.header.frame_id = "odom"
    assert not accepted(10.)


def test_receiver_quality_has_its_own_stamp():
    def accepted(status, stamp):
        return validate_solution(status, stamp, 5., .16, "FIX")["accepted"]

    assert accepted("FIX", 4.95)
    assert not accepted(None, None)
    assert not accepted("FLOAT", 5.)
    assert not accepted("FIX", 4.8)
    assert not accepted("FIX", float("nan"))
