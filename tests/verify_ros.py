"""Installed ROS checks of the Pilot CDR readers and C32 inputs. No publishers."""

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


def verify_c32(scan=None):
    """Use the installed geometry library on rays alone, independent of any route."""
    import numpy as np
    from ament_index_python.packages import get_package_prefix
    from tests.rc_fixture import LOCAL_SHAPE, Perception, near_rays
    if scan is None:
        from tests.rc_fixture import reference_scan as scan

    library = Path(get_package_prefix("autoracer_rc_adapter")) / "lib/libindoor_geometry.so"
    origin = np.array([-6., -6.])
    columns = np.zeros((360, 360), "f")
    ground = np.ones_like(columns)
    corridor = np.ones(LOCAL_SHAPE, bool)

    def echo(*objects, k=0):
        return scan(columns, ground, origin - 3, [0., 0.], 0., k, objects)

    rear = (-2., 0., 0., .3, .4, .5, "box")
    person = (4.85, 0., 0., .3, .5, 1.75, "person")
    wall = (2., 0., 0., .3, 2., 2., "box")
    clear, transform = echo()
    visible, _ = echo(person, rear)
    blocked, _ = echo(wall, person)
    require(np.array_equal(blocked, echo(wall)[0]), "return through wall")
    require(np.max(visible[:, 2]) > 1.1 and not np.array_equal(visible, echo(rear)[0]),
            "missing upper rings")
    require(not np.array_equal(clear, echo(k=1)[0]), "frozen scan at rest")
    require(np.max(np.linalg.norm(visible, axis=1)) <= 8.001, "sensor range")

    def observations(cloud):
        _, seen, info = Perception(library).update(cloud, transform, origin, corridor, 1., (0., 0., 0.))
        require(info["status"] == "OBSERVED", "unverified ground")
        return seen == 100

    require(not observations(clear).any(), "false obstacle on flat ground")
    seen = observations(visible)
    require(seen[113:127, 76:86].any() and seen[113:127, 211:222].any(),
            "front or rear obstacle missing from measured grid")
    require(not observations(blocked)[113:127, 211:222].any(), "hidden actor in perception")
    cells = np.full(LOCAL_SHAPE, -1, "i1")
    cells[120, 140] = 100
    near_rays(cells, clear[clear[:, 0] > 0], transform, origin)
    require(cells[120, 140] == 100 and cells[120, 141] == 0 and cells[120, 110] == -1,
            "missing rays or observed hits incorrectly cleared")
    # Regression for a spurious track on the empty Indoor road. A ray grazes
    # the wall from 0.1 micrometre below the edge at y = 0.
    columns[180:, 220] = 1.
    grazing, T = scan(columns, ground, origin - 3, [0., -1e-7], 0., 0)
    horizontal = grazing[(grazing[:, 0] > 0) & (abs(grazing[:, 1]) < .0001) & (grazing[:, 2] > 0)]
    require(len(horizontal) > 0 and (horizontal[:, 1] + T[1, 3] >= 0).all(),
            "grazing return projected into the adjacent free cell")
    return {"front_and_rear": int(seen.sum()), "clear_rays": len(clear)}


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
        print(json.dumps(verify_c32()))
