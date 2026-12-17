"""Optional ROS 2 cross-check of the two Pilot CDR readers. No nodes or publishers."""

from collections import Counter
import json
from pathlib import Path
import sys

from autoracer.bag import decode, open_bag
from autoracer.common import file_hash, local, require
from autoracer.episode import audit, checked_document
from autoracer.pipeline import EXTRA, _plan
from tests.verify import CASES


def verify(workspace):
    from rclpy.serialization import deserialize_message
    from autoware_planning_msgs.msg import Trajectory
    from autoware_control_msgs.msg import Control

    root = workspace / "data/episodes"
    results = {}
    for name, sha, *_ in CASES[:2]:
        folder = root / name
        meta = audit(folder)
        require(meta["manifest_sha256"] == sha, "sample changed")
        doc = checked_document(folder, meta)
        counts = Counter()
        for f in doc["recording"]["files"]:
            if not f["path"].endswith(".db3"):
                continue
            with open_bag(folder, f["path"]) as db:
                for topic, kind, encoding, t, raw in db.execute(
                    "SELECT name,type,serialization_format,timestamp,data FROM messages "
                    "JOIN topics ON topic_id=topics.id WHERE name IN (?,?)",
                    tuple(EXTRA),
                ):
                    require(
                        kind == EXTRA[topic][1]
                        and encoding == "cdr"
                        and topic in doc["requested_topics"],
                        "unexpected ROS layout",
                    )
                    if EXTRA[topic][0] == "plan":
                        event = _plan(t, raw)
                        msg = deserialize_message(raw, Trajectory)
                        require(
                            event.value == tuple(p.longitudinal_velocity_mps for p in msg.points[:2])
                            and msg.header.frame_id == "map",
                            "reference decode mismatch",
                        )
                        stamp = msg.header.stamp
                    else:
                        event = decode("gate", t, raw)
                        msg = deserialize_message(raw, Control)
                        require(event.value == msg.longitudinal.velocity, "control decode mismatch")
                        stamp = msg.stamp
                    require(event.sample == stamp.sec * 1_000_000_000 + stamp.nanosec, "stamp mismatch")
                    counts[topic] += 1
            require(file_hash(local(folder, f["path"])) == f["sha256"], "input changed")
        require(
            all(counts[t] == doc["recording"]["topics"][t]["count"] > 0 for t in EXTRA),
            "incomplete check",
        )
        results[name] = dict(counts)
    return results


def verify_hooke2():
    """Check installed message support, shared objects and launch descriptions only."""
    import importlib.util
    import subprocess

    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from can_msgs.msg import Frame
    from hooke2_msgs.msg import SteeringReport502, VcuReport505
    from rclpy.serialization import deserialize_message, serialize_message

    result = {}
    for message in (Frame, SteeringReport502, VcuReport505):
        initial = message()
        payload = serialize_message(initial)
        require(deserialize_message(payload, message) == initial, "CDR mismatch")
        result[message.__name__] = len(payload)
    for pkg in ("can_driver", "hooke2_interface"):
        target = Path(get_package_prefix(pkg)) / "lib" / pkg / pkg
        deps = subprocess.check_output(["ldd", str(target)], text=True)
        require("not found" not in deps, "unresolved library for " + pkg)
        result[pkg] = "linked"
    folder = Path(get_package_share_directory("autoracer_hooke2_bringup")) / "launch"
    for name in ("race", "sensing", "vehicle"):
        spec = importlib.util.spec_from_file_location(name, folder / (name + ".launch.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        count = len(module.generate_launch_description().entities)
        require(count > 0, "empty launch description")
        result[name] = count
    return result


if __name__ == "__main__":
    if sys.argv[1:] == ["--hooke2"]:
        print(json.dumps(verify_hooke2(), indent=2))
    else:
        workspace = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
        print(json.dumps(verify(workspace), indent=2))
