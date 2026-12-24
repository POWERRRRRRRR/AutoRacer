"""B1 isolated 50 Hz downstream test with concurrent ROS NDT and independent scan ICP.
Reads a sealed recording. Commands are logged only. No simulated or physical actuation."""

import gc, json, os, sys, time, hashlib, tempfile, threading, queue, collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from simulation.carmaker import pix_live as live, pix_server as server, pix_world as world, pix_gnss
from simulation.carmaker import pix_sensors as raw, pix_stream as stream


PERIOD_NS = 20_000_000
WARMUP = 10


def eligible(results, tick, deadline):
    """Only a completed scan from the preceding revolution can enter the control cycle."""
    if not tick or tick % 5 or tick - 5 not in results:
        return None
    finish, row = results[tick - 5]
    if finish > deadline or row["ndt"] is None or row["blocked_start"]:
        return None
    return dict(stamp=tick - 5, ndt=row["ndt"], refined=row["refined"])


def scan_prior(frame, tick):
    """The feedback estimate must be from the current cycle, before this scan."""
    if frame["tick"] != tick:
        raise ValueError("mismatched estimate epoch")
    x, y, heading, active, halted = frame["output"][:5]
    if not active or halted:
        return None
    prior = [x, y, frame["height"], heading]
    if any(v is None for v in prior) or not np.isfinite(prior).all():
        raise ValueError("invalid scan prior")
    return prior


def matching(root, seed_map, match, emit, advance, maps):
    """ROS worker for the bounded-latency replay. Never instantiate a second controller."""
    inertial = stream.Inertial()
    tick = 0
    seed = None
    stamp = -1
    print("READY", flush=True)
    while True:
        packet = stream.read_frame(sys.stdin.buffer, tick)
        if packet is None:
            return
        data, cloud = packet
        feedback = json.loads(sys.stdin.buffer.readline())
        guess = scan_prior(feedback, tick)
        m = inertial.level(data)
        fix = m["fix"]
        speed, rate = feedback["v"], stream.motion(m)[1]
        xyz = inertial.deskew(cloud, m["imu"], speed)
        starting = not feedback["output"][3]
        if starting and fix and fix[1] == 0 and tick - fix[0] <= stream.MAX_AGE and fix[0] > stamp:
            if seed is None:
                seed_map(fix[2:])
            seed, stamp = fix[2:], fix[0]
        if starting and seed is not None and tick - stamp <= stream.MAX_AGE:
            guess = seed
        emit(tick, m, cloud, speed, rate)
        measured = refined = None
        if guess is not None and len(cloud):
            xyz = xyz[(np.sum(xyz**2, axis=1) > 4) & (np.sum(xyz**2, axis=1) < 60**2)]
            if len(xyz) >= 150:
                level = Rotation.from_euler("xy", m["imu"][:2])
                measured = match(tick, xyz @ level.as_matrix().T, 1.0, guess, speed)
                if measured is not None:
                    refined = maps.refine(stream.structural_points(xyz, level), measured)
        blocked = bool(starting and measured and not stream.initial_agreement(guess, measured, refined))
        print(
            json.dumps(
                dict(tick=tick, ndt=measured, refined=refined, blocked_start=blocked), allow_nan=False
            ),
            flush=True,
        )
        advance(tick, speed, rate, None if blocked else measured, feedback["output"])
        print(json.dumps(dict(tick=tick)), flush=True)
        tick += 1


def submit_sweep(channel, tick, points, motion, seed):
    """Drop a whole sweep on overload, keeping a complete history for the next one."""
    if not len(points) or seed is None:
        return True
    if len(motion) != 5 or any(t != tick - 4 + i for i, (t, _, _) in enumerate(motion)):
        raise ValueError("incomplete scan motion")
    try:
        channel.put_nowait((tick, points, tuple(motion), seed))
        return True
    except queue.Full:
        return False


def observer():
    import multiprocessing as mp

    root = Path("/tmp/replay")
    tree = stream.MapTiles(root / "map.pcd").tree
    mpc = mp.get_context("fork")
    send_queue = mpc.Queue(1)
    replies = mpc.Queue()

    def engine():
        while True:
            item = send_queue.get()
            if item is None:
                return
            now, points, motion, seed = item
            step = stream.Inertial()
            for t, imu, speed in motion:
                xyz = step.deskew(points if t == now else points[:0], imu, speed)
            if seed is not None:
                rr = np.sum(xyz**2, axis=1)
                keep = xyz[(rr > 9.0) & (rr < 676.0)]
                pts = keep[np.linspace(0, len(keep) - 1, min(len(keep), 1500), dtype=int)].astype(float)
                initial = Rotation.from_euler("xyz", [imu[0], imu[1], seed[2]])
                center, rot, ok = raw.register_cloud(
                    tree, pts, np.array([*seed[:2], seed[3]]), initial, 5
                )
                if ok and np.linalg.norm(center[:2] - seed[:2]) < 0.27:
                    replies.put(
                        (
                            now,
                            [
                                float(center[0]),
                                float(center[1]),
                                float(rot.as_euler("xyz")[2]),
                                float(center[2]),
                            ],
                        )
                    )

    runner = mpc.Process(target=engine, daemon=True)
    runner.start()
    inertial, scale = stream.Inertial(), stream.RollingScale()
    drive = stream.Feedback(root)
    history = collections.deque(maxlen=10)
    motion = collections.deque(maxlen=5)
    dropped = 0
    tick = 0
    z = None
    gc.collect()
    gc.disable()  # Finite replay in a disposable worker.
    print("READY", flush=True)
    try:
        while True:
            packet = stream.read_frame(sys.stdin.buffer, tick)
            if packet is None:
                return
            inputs, _ = packet
            assert inputs["n"] == 0
            update = json.loads(sys.stdin.buffer.readline())
            begin = time.monotonic_ns()
            m = inertial.level(inputs)
            v, rate = stream.motion(m)
            speed = v * scale.value
            ndt = ref = None
            epoch = mode = None
            if tick % 5 == 0 and tick:
                while True:
                    try:
                        stamp, backup = replies.get_nowait()
                    except queue.Empty:
                        break
                    if stamp == tick - 5:
                        mode, ndt = "icp", backup
                if update is not None:
                    assert update["stamp"] == tick - 5
                    ndt, ref = update["ndt"], update["refined"]
                    mode = "ndt"
                if ndt is not None:
                    epoch = tick - 5
            out = drive.update(tick, speed, rate, m["fix"], ndt, ref, scan_stamp=epoch)
            flags = drive.decisions
            dz = -0.02 * speed * np.tan(m["imu"][1])
            history.append((tick, v, rate, flags, dz))
            if z is not None:
                z += dz
            if tick % 5 == 0 and tick:
                if flags["scan"]:
                    z = ndt[3] + sum(e[-1] for e in history if e[0] > epoch)
                if drive.calibrate:
                    for i, u, w, d, _ in history:
                        if i > tick - 5:
                            break
                        use = i == epoch and flags["scan"]
                        scale.validated(i, u, w, ndt if use else None, dict(d, scan=use))
            cost = (time.monotonic_ns() - begin) / 1e6
            print(
                json.dumps(
                    dict(
                        tick=tick,
                        mode=mode,
                        used=flags["scan"],
                        v=speed,
                        height=z,
                        windows=scale.windows,
                        dropped=dropped,
                        compute=cost,
                        output=out,
                    ),
                    allow_nan=False,
                ),
                flush=True,
            )
            # The current cloud cannot affect this cycle. Transfer it *after*
            # replying, so it can be deskewed for the next revolution.
            if tick % 5 == 0:
                full, cloud = stream.read_frame(sys.stdin.buffer, tick)
                assert dict(full, n=0) == inputs
            else:
                cloud = packet[1]
            seed = None
            if len(cloud) and z is not None and out[3] and not out[4]:
                seed = [*out[:3], z]
            motion.append((tick, m["imu"], speed))
            if not submit_sweep(send_queue, tick, cloud, motion, seed):
                dropped += 1
            tick += 1
    finally:
        drive.close()
        send_queue.put(None, timeout=5)
        runner.join(5)
        assert runner.exitcode == 0


def trial(program):
    assert os.uname().nodename == "b1-4090"
    base = Path.cwd().parent
    receipt = json.loads((base / "execution.json").read_text())
    for name, expected in (receipt["inputs"] | receipt["compiled"]).items():
        assert hashlib.sha256((base / name).read_bytes()).hexdigest() == expected
    config = json.loads((base / "conditions.json").read_text())
    assert config["loss"] in (None, 600, 2600) and config["calibrate"]
    tmp = Path(tempfile.mkdtemp(dir=base.parent, prefix="autoracer-audit."))
    print(tmp, flush=True)
    a = np.load(base / "axis.npy")
    scenario = pix_gnss.scenario(
        a, json.loads((base / "profiles.json").read_text()), "downhill", config["seed"], config["fog"]
    )
    simulator = world.World(
        tmp, base / "scene.glb", a, scenario, rolling=True, fog=config["fog"], loss=config["loss"]
    )
    rows = [json.loads(r) for r in (base / "feedback.jsonl").open()]
    states = np.loadtxt(base / "plant.txt", usecols=range(3, 19))
    assert len(rows) == len(states)
    packets = []
    headers = []
    try:
        for t, r in enumerate(rows):
            m, points = simulator.sense(t, states[t])
            blob = points.tobytes()
            assert m == r["sensor"] and hashlib.sha256(blob).hexdigest() == r["cloud_sha256"], t
            packets.append(json.dumps(m).encode() + b"\n" + blob)
            headers.append(json.dumps(dict(m, n=0)).encode() + b"\n")
    finally:
        simulator.close()
    cmd = server.isolated(base)
    worker = cmd[: cmd.index("-m")] + ["-c", program + "\nobserver()"]
    cmd[cmd.index("stream")] = "timed"
    requests = queue.Queue()
    results = {}
    seen = []
    with live.process(cmd, tmp / "ros.log") as primary, live.process(worker, tmp / "err.log") as proc, (
        tmp / "samples.jsonl"
    ).open("x") as trace:
        assert live.receive(primary, 110) == live.receive(proc, 110) == b"READY\n"

        def matcher():
            while True:
                item = requests.get()
                if item is None:
                    break
                j, observation = item
                payload = packets[j]
                if (
                    j >= WARMUP
                    and j % 5 == 0
                    and time.monotonic_ns() - start - (j - WARMUP) * PERIOD_NS > 25_000_000
                ):
                    payload = headers[j]
                live.send(primary, payload + json.dumps(observation, allow_nan=False).encode() + b"\n")
                r = json.loads(live.receive(primary))
                assert r["tick"] == j
                results[j] = (time.monotonic_ns(), r)
                assert json.loads(live.receive(primary))["tick"] == j
            live.send(primary, b"END\n")

        thread = threading.Thread(target=matcher, daemon=True)
        thread.start()
        # First scan and map initialization are separate from the timed section.
        for t, packet in enumerate(packets):
            if t == WARMUP:
                waiting = time.monotonic()
                while 9 not in results:
                    assert time.monotonic() - waiting < 35.0
                    time.sleep(0.001)
                # Avoid global sweeps of the retained recording while the clock
                # runs. Only this finite harness and worker disable cyclic GC.
                gc.collect()
                gc.disable()
                start = time.monotonic_ns()
            if t >= WARMUP:
                target = start + (t - WARMUP) * PERIOD_NS
                left = target - time.monotonic_ns()
                if left > 0:
                    time.sleep(left * 1.0e-9)
            released = time.monotonic_ns()
            update = eligible(results, t, target if t >= WARMUP else released)
            live.send(proc, headers[t] + json.dumps(update).encode() + b"\n")
            rr = json.loads(live.receive(proc))
            end = time.monotonic_ns()
            requests.put((t, {key: rr[key] for key in ("tick", "output", "height", "v")}))
            if t % 5 == 0:
                live.send(proc, packet)
            assert rr["tick"] == t
            if t >= WARMUP:
                rr.update(total=(end - target) / 1e6, jitter=(released - target) / 1e6)
            seen.append(rr)
            print(json.dumps(rr), file=trace)
            if t % 1000 == 0:
                print("control", t, "NDT worker", len(results), "stop", rr["output"][4], flush=True)
        live.send(proc, b"END\n")
        requests.put(None)
        thread.join(120)
        assert proc.wait(30) == primary.wait(30) == 0 and len(results) == len(rows)
    gc.enable()
    q = np.array(
        [
            list(map(float, line.split()[1:]))
            for line in (base / "states.txt").open()
            if line.startswith("S ")
        ]
    )
    out = np.array([r["output"] for r in seen])
    active = np.flatnonzero((out[:, 3] > 0) & (out[:, 4] == 0))
    halt = np.flatnonzero(out[:, 4])
    first = int(halt[0]) if len(halt) else None

    def times(key):
        return np.percentile([r[key] for r in seen[WARMUP:]], [50, 95, 99, 100]).tolist()

    summary = dict(
        session=base.name,
        case=config["name"],
        ticks=len(rows),
        timed=len(rows) - WARMUP,
        icp_used=sum(r["used"] and r["mode"] == "icp" for r in seen),
        ndt_used=sum(r["used"] and r["mode"] == "ndt" for r in seen),
        windows=seen[-1]["windows"],
        backup_drops=seen[-1]["dropped"],
        stop_tick=first,
        locked=bool(first is not None and np.all(out[first:, 4]) and np.all(out[first:, 6] == 0)),
        controller=times("compute"),
        total=times("total"),
        jitter=times("jitter"),
        late=sum(r["total"] > 20 for r in seen[WARMUP:]),
        fault_to_command_ms=(
            ((first - config["loss"]) * 20 + seen[first]["total"])
            if config["loss"] is not None and first and first >= config["loss"]
            else None
        ),
        timed_from=WARMUP,
        source_sha256=hashlib.sha256(program.encode()).hexdigest(),
        scope="B1 fixed measurement replay with 100 ms scan latency. Excludes startup, bus, actuator and vehicle response.",
        errors=live.pose_metrics(q[active], out[active, :3]) if len(active) else None,
        sha256=hashlib.sha256((tmp / "samples.jsonl").read_bytes()).hexdigest(),
    )
    (tmp / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)
    assert len(active) and active[0] <= WARMUP
    assert not summary["late"], "missed 20 ms controller deadline"
    if config["loss"] is None:
        assert first is None, "unexpected protection stop"
    else:
        assert (
            summary["locked"]
            and summary["fault_to_command_ms"] is not None
            and summary["fault_to_command_ms"] <= 320
        )
    assert summary["errors"]["pose_p95_m"] <= 0.2 and summary["errors"]["pose_peak_m"] <= 0.4
    assert summary["errors"]["along_peak_m"] <= 0.4 and summary["errors"]["pose_yaw_p95_deg"] <= 1.5
