"""Read only the four reviewed ROS 2 Humble CDR layouts from sealed SQLite bags."""
from collections import Counter
from contextlib import closing, contextmanager
from dataclasses import dataclass
import math
import sqlite3
import struct

from .common import checkpoint, file_hash, local, number, parse, require

STREAMS = {
    "/system/race_runtime/state": ("state", "std_msgs/msg/String"),
    "/control/command/control_cmd": ("gate", "autoware_control_msgs/msg/Control"),
    "/vehicle/status/velocity_status": ("speed", "autoware_vehicle_msgs/msg/VelocityReport"),
    "/localization/kinematic_state": ("odom", "nav_msgs/msg/Odometry"),
}
NS = 1_000_000_000


@dataclass(frozen=True)
class Event:
    sample: int
    received: int
    kind: str
    value: object


def decode(kind, timestamp, data):
    require(data[:4] == b"\x00\x01\x00\x00", "unsupported CDR")
    if kind == "state":
        length, = struct.unpack_from("<I", data, 4)
        require(0 < length <= len(data)-8 and data[7+length] == 0, "state length")
        state = parse(data[8:7+length])
        require(number(state["stamp"]), "state time")
        stamp = round(state["stamp"] * NS)
        value = (state["state"] == "ACTIVE" and state["gear"] == 2
                 and state["control_mode"] == 1 and all(state[key] is True for key in
                 ("control_enabled", "engaged", "final_control_fresh", "ndt_pose_fresh")))
    else:
        sec, ns = struct.unpack_from("<iI", data, 4)
        require(0 <= ns < NS, "nanosecond field")
        stamp = sec * NS + ns
        if kind == "gate":
            # Encapsulation (4), two times (16), padded Lateral (28),
            # two Longitudinal times (16), then signed velocity in m/s.
            require(len(data) == 80, "Control layout")
            value, = struct.unpack_from("<f", data, 64)
        elif kind == "speed":
            require(len(data) == 40 and data[12:26] == b"\x0a\0\0\0base_link\0",
                    "VelocityReport layout or frame")
            value, = struct.unpack_from("<f", data, 28)
        else:
            require(kind == "odom" and len(data) == 716 and
                    data[12:34] == b"\x04\0\0\0map\0\x0a\0\0\0base_link\0", "Odometry layout or frame")
            # Both strings padded relative to CDR payload. Pose starts at 36,
            # Twist follows seven doubles and the 36-double pose covariance.
            x, y, _, a, b, c, w = struct.unpack_from("<7d", data, 36)
            speed, _, _, _, _, rate = struct.unpack_from("<6d", data, 380)
            require(math.isclose(a*a+b*b+c*c+w*w, 1, abs_tol=1e-4), "quaternion")
            yaw = math.atan2(2*(w*c+a*b), 1-2*(b*b+c*c))
            value = (x, y, yaw, speed, rate)
    require(0 < stamp <= timestamp, "inconsistent stamp or unavailable receive time")
    return Event(stamp, timestamp, kind, value)


@contextmanager
def open_bag(root, name):
    path = local(root, name)
    wal = path.with_name(path.name + "-wal")
    require(not wal.is_symlink() and (not wal.exists() or wal.stat().st_size == 0), "pending WAL")
    with closing(sqlite3.connect(path.resolve().as_uri()+"?mode=ro&immutable=1", uri=True)) as db:
        db.execute("PRAGMA query_only=ON")
        db.execute("PRAGMA trusted_schema=OFF")
        db.execute("PRAGMA temp_store=MEMORY")
        require(db.execute("SELECT count(*) FROM sqlite_master WHERE type='table' "
                           "AND name IN ('messages','topics')").fetchone()[0] == 2, "bag tables")
        yield db


def observed_counts(root, record):
    """Aggregate metadata only. Do not deserialize undeclared message payloads."""
    counts = Counter()
    for f in record["files"]:
        if f["path"].endswith(".db3"):
            with open_bag(root, f["path"]) as db:
                for topic, n in db.execute("SELECT name,count(*) FROM messages "
                                           "JOIN topics ON topic_id=topics.id GROUP BY name"):
                    counts[topic] += n
    declared = Counter({k: v["count"] for k,v in record["topics"].items()})
    require(counts == declared, "observed topic counts disagree")
    return counts


def read_events(root, doc):
    require(doc["storage"]["plugin"] == "sqlite3", "unsupported storage")
    record = doc["recording"]
    dbs = {}
    for f in record["files"]:
        name = f["path"]
        if name.endswith(".db3"):
            dbs[name] = f["sha256"]
    counts = Counter()
    events = []
    total = 0
    for name in sorted(dbs, key=lambda x: int(x.rsplit("_", 1)[1][:-4])):
        with open_bag(root, name) as db:
            total += db.execute("SELECT count(*) FROM messages").fetchone()[0]
            ids = {}
            for i, topic, msg_type, fmt in db.execute("SELECT id,name,type,serialization_format FROM topics"):
                if topic in STREAMS:
                    require(msg_type == STREAMS[topic][1] and fmt == "cdr", "topic type or format")
                    ids[i] = topic
            marks = ",".join("?" for _ in ids)
            for i, t, data in db.execute(
                    f"SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ({marks}) "
                    "ORDER BY timestamp,id", tuple(ids)):
                checkpoint()
                topic = ids[i]
                counts[topic] += 1
                events.append(decode(STREAMS[topic][0], t, data))
        require(file_hash(local(root, name)) == dbs[name], "database changed")
    require(total == record["message_count"], "bag count mismatch")
    for topic, (_, msg_type) in STREAMS.items():
        info = record["topics"].get(topic, {})
        require(topic in doc["requested_topics"] and info.get("type") == msg_type
                and counts[topic] == info.get("count") and counts[topic] > 0, "stream mismatch")
    events.sort(key=lambda e: e.received)  # stable across split index, then SQLite id
    return events, dict(counts), dbs
