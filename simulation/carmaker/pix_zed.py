"""Offline ZED X shadow. Only the decoder sees video. Only this evaluator sees a reference."""

from collections import Counter
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation

from autoracer import bag, episode
from autoracer.common import canonical, digest, file_hash, local, number, parse, require


NS = bag.NS
# Diagnostic limits. Do not interpret these as real-time or control guarantees.
MAX_AGE = 100_000_000
MAX_SKEW = 10_000_000
# Flag gross coordinate jumps even if SDK confidence is 100. Twice the highest
# study speed leaves headroom for overspeed. This is not a driving threshold.
JUMP_MPS = 2 * 60 / 3.6
DECODER = Path(__file__).with_name("pix_zed_svo.py")


def stats(values):
    if not values:
        return None
    median, p95, peak = np.percentile(np.abs(values), [50, 95, 100])
    return dict(count=len(values), median=float(median), p95=float(p95), peak=float(peak))


def run_decoder(svo, out, *, roles=False):
    cache = out / "cache"
    cache.mkdir()
    try:
        proc = subprocess.run(
            [sys.executable, "-I", "-S", "-B", str(DECODER.resolve()), str(svo.resolve()),
             *(["--roles"] if roles else [])],
            cwd=out, env=dict(os.environ, TMPDIR=str(out), CUDA_CACHE_PATH=str(cache),
                              XDG_CACHE_HOME=str(cache)), timeout=3600,
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
    except subprocess.TimeoutExpired:
        require(False, "离线 ZED 处理超时")
    require(proc.returncode != 3, "需要本机 ZED SDK 与匹配的 pyzed")
    require(proc.returncode == 0, "ZED X 双目录像无法完整解码或跟踪不可用")


def alignment(doc, svo_sha, reference_sha, device_sha):
    require(doc.get("svo_sha256") == svo_sha and doc.get("manifest_sha256") == reference_sha
            and doc.get("device_sha256") == device_sha and doc.get("same_capture") is True,
            "相机、录制会话或设备不匹配")
    dt = doc.get("camera_time_to_ros_sec")
    require(doc.get("camera_frame") == "zed_left_flu" and doc.get("approved") is True
            and doc.get("evidence") and number(dt) and abs(dt) <= .5, "缺少有效时空标定")
    matrix = np.asarray(doc["T_base_camera"])
    require(matrix.shape == (4, 4) and matrix.dtype.kind in "iuf" and np.isfinite(matrix).all()
            and np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-8, rtol=0), "无效相机变换")
    rot = matrix[:3, :3].astype(float)
    require(np.allclose(rot.T @ rot, np.eye(3), atol=1e-6, rtol=0) and
            abs(np.linalg.det(rot) - 1) < 1e-6, "无效相机旋转")
    return np.linalg.inv(matrix), round(dt * NS)


def transform(row, camera_from_base):
    if row["tracking"] != "OK" or row["odometry"] != "OK":
        return None, "tracking_lost"
    if row["fusion"] != "VISUAL_INERTIAL":
        return None, "no_vio"
    if not 0 < row["confidence"] <= 100:
        return None, "no_confidence"
    pose = row["pose"]
    if (not isinstance(pose, list) or len(pose) != 7 or not all(map(number, pose))
            or abs(np.linalg.norm(pose[3:]) - 1) > 1e-4):
        return None, "bad_pose"
    world = np.eye(4)
    world[:3, :3] = Rotation.from_quat(pose[3:]).as_matrix()
    world[:3, 3] = pose[:3]
    # Left optical centre in FLU. Apply the complete lever arm before differencing.
    return world @ camera_from_base, None


def motion(previous, current, seconds):
    relative = previous[:3, :3].T @ current[:3, :3]
    delta = previous[:3, :3].T @ (current[:3, 3] - previous[:3, 3])
    yaw = math.atan2(relative[1, 0], relative[0, 0])
    return dict(forward_mps=float(delta[0] / seconds), yaw_rate_rad_s=yaw / seconds,
                displacement_m=delta.tolist(), yaw_rad=yaw)


def reference_samples(events, times):
    """Never use the next sample to hide latency. Reject reordered or stale references."""
    ordered = iter(events)
    pending = next(ordered, None)
    last = {}
    for t in times:
        while pending is not None and pending.received <= t:
            item = pending
            pending = next(ordered, None)
            if item.kind in ("speed", "odom"):
                require(item.sample <= item.received and
                        (item.kind not in last or item.sample > last[item.kind].sample),
                        "车辆观测时钟回退或重复")
                last[item.kind] = item
        yield {k: v for k, v in last.items() if 0 <= t - v.sample <= MAX_AGE}


def compare(z, before, now, start, end):
    """Reference channels are estimates. Report disagreement, never a truth error."""
    residual = {}
    if "speed" in now and end - now["speed"].sample <= MAX_SKEW:
        residual["speed_mps"] = z["forward_mps"] - now["speed"].value
    if "odom" in now and end - now["odom"].sample <= MAX_SKEW:
        residual["yaw_rate_rad_s"] = z["yaw_rate_rad_s"] - now["odom"].value[4]
    if ("odom" in before and "yaw_rate_rad_s" in residual
            and start - before["odom"].sample <= MAX_SKEW
            and before["odom"].sample < now["odom"].sample):
        x, y, yaw = before["odom"].value[:3]
        dx, dy = now["odom"].value[0] - x, now["odom"].value[1] - y
        a, b = z["displacement_m"][:2]
        residual["local_xy_m"] = math.hypot(
            a - dx * math.cos(yaw) - dy * math.sin(yaw),
            b + dx * math.sin(yaw) - dy * math.cos(yaw))
    return residual


def summarize(meta, rows, out, *, calibration=None, events=()):
    fps = meta["fps"]
    require(meta["model"] == "ZED_X" and meta["frame"] == "zed_left_flu"
            and number(fps) and 0 < fps <= 120 and len(rows) == meta["count"] >= 2,
            "不完整的双目测量")
    times = [r["stamp_ns"] for r in rows]
    require(all(type(t) is int and t > 0 and rows[i]["index"] == i and
                (i == 0 or t > times[i-1]) for i, t in enumerate(times)),
            "相机时钟重复、倒序或缺少索引")
    camera_from_base, offset = calibration if calibration is not None else (np.eye(4), 0)
    references = reference_samples(events if calibration is not None else (), (t + offset for t in times))
    counts, fusion = Counter(), Counter()
    skew, elapsed, deviations, jumps = [], [], {}, []
    prev, prior = None, {}
    max_gap = round(1.5 * NS / fps)
    with (out / "motion.jsonl").open("xb") as stream:
        for i, (row, ref) in enumerate(zip(rows, references)):
            t = times[i]
            imu = row["imu"]
            if imu is not None:
                skew.append((imu["stamp_ns"] - t) / 1e6)
            elapsed.append(row["decode_ns"] / 1e6)
            fusion[row["fusion"]] += 1
            pose, reason = transform(row, camera_from_base)
            if reason is None:
                if prev is None:
                    reason = "warmup"
                elif t - times[i-1] > max_gap:
                    reason = "image_gap"
                else:
                    dt = (t - times[i-1]) / NS
                    distance = math.dist(pose[:3, 3], prev[:3, 3])
                    if distance > JUMP_MPS * dt:
                        jumps.append(dict(index=i, stamp_ns=t, interval_s=dt,
                                          distance_m=distance, confidence=row["confidence"]))
                        # Discard both the jump and the next interval touching this pose.
                        pose, reason = None, "pose_jump"
            sample = dict(stamp_ns=t, interval=reason or "ok", motion=None, disagreement=None)
            counts[sample["interval"]] += 1
            if not reason:
                m = motion(prev, pose, dt)
                sample["motion"] = m
                if calibration is not None:
                    sample["reference_age_ns"] = {k: t + offset - r.sample for k, r in ref.items()}
                    diff = compare(m, prior, ref, times[i-1]+offset, t+offset)
                    sample["disagreement"] = diff or None
                    for k, value in diff.items():
                        deviations.setdefault(k, []).append(value)
            stream.write(canonical(sample) + b"\n")
            prev, prior = pose, ref
    return dict(frame="base_link" if calibration is not None else "zed_left_flu",
                duration_s=(times[-1]-times[0])/NS, intervals=dict(counts), fusion=dict(fusion),
                camera_imu_samples=len(skew), imu_missing=len(rows)-len(skew),
                imu_after_image=sum(x > 0 for x in skew),
                abs_imu_image_ms=stats(skew), sdk_offline_ms=stats(elapsed),
                image_gap_count=int(np.sum(np.diff(times) > max_gap)),
                jump_limit_mps=JUMP_MPS, jumps=jumps,
                zero_confidence=sum(r["confidence"] == 0 for r in rows),
                abs_disagreement={k: stats(v) for k, v in deviations.items()})


def read_reference(root):
    """Only the two read-only motion topics, never a control, /tf or truth topic."""
    if (root / episode.MANIFEST).is_file():
        audit = episode.audit(root)
        require(audit["sealed_checksums"] == "match", "车辆录包未封存")
        doc = episode.checked_document(root, audit)
        files = {r["path"]: r["sha256"] for r in doc["recording"]["files"]
                 if r["path"].endswith(".db3")}
        identity = dict(kind="episode", manifest_sha256=audit["manifest_sha256"],
                        outcome=audit["outcome"], use=audit["use"])
    else:
        # Raw Hooke2 Humble rosbag2 directory. Identity covers the exact split files.
        metadata = local(root, "metadata.yaml")
        files = {p.name: file_hash(local(root, p.name)) for p in sorted(root.glob("*.db3"))}
        require(files and not list(root.glob("*.mcap")), "需要完整的 SQLite3 ROS 2 录包")
        identity = dict(kind="rosbag2", use="diagnostics_only",
                        manifest_sha256=digest(canonical([file_hash(metadata), files])))
    events = []
    counts = Counter()
    for name, sha in files.items():
        with bag.open_bag(root, name) as db:
            for topic, (kind, message_type) in bag.STREAMS.items():
                if kind not in ("speed", "odom"):
                    continue
                for topic_id, actual, fmt in db.execute(
                        "SELECT id,type,serialization_format FROM topics WHERE name=?", (topic,)):
                    require((actual, fmt) == (message_type, "cdr"), "车辆观测消息类型不匹配")
                    for arrival, data in db.execute(
                            "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id",
                            (topic_id,)):
                        event = bag.decode(kind, arrival, data)
                        require(np.isfinite(event.value).all(), "无效车辆观测")
                        events.append(event)
                        counts[kind] += 1
        require(file_hash(local(root, name)) == sha, "车辆录包变化")
    require(counts["odom"] and counts["speed"], "缺少车辆速度或融合里程计")
    events.sort(key=lambda v: v.received)
    return dict(identity, counts=dict(counts)), events


def pix_coverage(root):
    """Archived CarMaker inputs have no image stream or shared camera clock."""
    summary = parse(local(root, "summary.json").read_bytes())
    log = local(root, "feedback.jsonl")
    require(file_hash(local(root, "plan.json")) == summary["plan_sha256"]
            and file_hash(log) == summary["feedback_sha256"], "PIX 记录变化")
    frames = 0
    with log.open("rb") as stream:
        for raw in stream:
            sensor = parse(raw)["sensor"]
            require(set(sensor) == {"tick", "imu", "wheels", "steer", "fix", "n"}
                    and sensor["tick"] == frames, "未识别的 PIX 传感器合同")
            frames += 1
    require(frames, "缺少 PIX 观测")
    return dict(status="no_stereo_in_pix", frames=frames, camera_frames=0,
                feedback_sha256=summary["feedback_sha256"], passed=False)


def study(archive, svo=None, reference=None, alignment_file=None, *, roles=False):
    require(not roles or svo is not None, "--roles 需要 ZED X 双目 SVO2")
    require(not alignment_file or (svo and reference), "时空标定需要同次录像和车辆记录")
    pix_record = reference is not None and (reference / "feedback.jsonl").is_file()
    require(not (pix_record and svo), "实拍 SVO2 不可与 CarMaker 轨迹拼接")
    require(pix_record or svo is not None, "需要 ZED X .svo2 或待检查的 PIX 目录")
    archive.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="zed-study-", dir=archive)).resolve()
    report = dict(execution_authorized=False, offline=True, paired=False, independent_truth=False,
                  evaluator_sha256=file_hash(Path(__file__)), decoder_sha256=file_hash(DECODER))
    if pix_record:
        report.update(pix_coverage(reference))
    else:
        svo = local(svo.parent, svo.name)
        require(svo.suffix.lower() == ".svo2" and svo.stat().st_size > 0, "需要非空双目 SVO2")
        source_sha = file_hash(svo)
        if roles:
            from . import pix_zed_roles
            pix_zed_roles.opencv()
            run_decoder(svo, out, roles=True)
        else:
            run_decoder(svo, out)
        require(file_hash(svo) == source_sha, "解码期间 SVO2 已变化")
        with (out / "zed.jsonl").open("rb") as stream:
            meta = parse(next(stream, b""))
            rows = [parse(line) for line in stream]
        require(rows, "无相机观测")
        events, calibration = [], None
        status = "camera_only"
        if reference is not None:
            info, events = read_reference(reference)
            report["reference"] = info
            lo, hi = min(e.sample for e in events), max(e.sample for e in events)
            if alignment_file is not None:
                raw = local(alignment_file.parent, alignment_file.name).read_bytes()
                calibration = alignment(parse(raw), source_sha, info["manifest_sha256"],
                                        meta["device_sha256"])
                report["alignment_sha256"] = digest(raw)
            offset = calibration[1] if calibration else 0
            overlap = min(hi, rows[-1]["stamp_ns"] + offset) - max(lo, rows[0]["stamp_ns"] + offset)
            report["clock_overlap_s"] = max(0, overlap) / NS
            status = "unverified_alignment" if overlap > 0 else "no_overlap"
            if overlap <= 0:
                calibration = None
        analysis = summarize(meta, rows, out, calibration=calibration, events=events)
        if roles:
            report["roles"] = pix_zed_roles.analyze(meta, rows, out)
        usable = analysis["intervals"].get("ok", 0) > 0
        complete = not roles or all(report["roles"]["observed"].values())
        if calibration is not None:
            report["paired"] = len(analysis["abs_disagreement"]) == 3
            status = "compared" if report["paired"] else "insufficient_reference"
        report.update(analysis, camera=meta, svo_sha256=source_sha,
                      status=(status if complete else "incomplete_roles") if usable else "no_vio_intervals",
                      passed=usable and complete and (reference is None or report["paired"]),
                      measurements_sha256=file_hash(out / "zed.jsonl"),
                      motion_sha256=file_hash(out / "motion.jsonl"))
    summary = out / "summary.json"
    summary.write_bytes(canonical(report) + b"\n")
    return dict(report, summary=str(summary))
