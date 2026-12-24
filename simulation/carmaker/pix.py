"""Native Hooke plant trials, outside the operational Plan 5 release."""

import gzip
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

from autoracer.common import canonical, require
from autoracer.simulation import MESSAGE, SOCKET

from . import pix_vehicle as car
from .transport import launch

HERE = Path(__file__).resolve().parent
FILTER = (
    HERE.parents[1]
    / "src/core/autoracer_localization/include/autoracer_localization/pose_filter.hpp"
)
ARCHIVE = HERE.parents[1] / "dist/tm99/pix"
# The camera receipt lists resident mesh pages by kind. Older recast
# recordings tracked only the near charts and must remain reproducible.
MIP_MESH_KINDS = {"recast": (3,), "layered": (1, 2, 3, 4, 5), "restored": (1, 2, 3, 4, 5)}
MIP_CAMERAS = ("refined", *MIP_MESH_KINDS)
# Measurements only. All probes use the same frozen pace configuration.
SENSOR_PROBES = (
    "clean", "gnss", "lidar", "dual", "imu-zero", "wheel-zero", "one-wheel",
    "steer-zero", "gnss-bias", "gyro-bias", "wheel-bias", "steer-bias",
)


def extract_trace(dest, returncode):
    """An abort can have valid partial telemetry. It never earns a finish."""
    raw = (dest / "response").read_bytes()
    prefix, marker, trace = raw.partition(b"TRACE.gz\n")
    require(marker, "未收到车模数据，查看 " + str(dest / "errors.txt"))
    if returncode:
        end = b"ABORT\n"
        require(
            b"CarMaker failed" in (dest / "errors.txt").read_bytes(),
            "CarMaker 运行中断 " + str(dest),
        )
    else:
        end = b"DONE\n"
        require(trace.endswith(end), "仿真响应不完整 " + str(dest))
        trace = trace[: -len(end)]
    rows = gzip.decompress(trace)
    require(
        all(r.startswith(b"S ") and len(r.split()) == 27 for r in rows.splitlines()),
        "车模响应缺列或混入日志，保留原件 " + str(dest),
    )
    require(rows.startswith(b"S "), "未进入仿真，查看 " + str(dest / "errors.txt"))
    (dest / "states.txt").write_bytes(prefix + rows + end)


def trial(
    variant,
    reference=None,
    frozen=None,
    long_preview=False,
    *,
    surface="native",
    controller="pursuit",
    stress=False,
    lut=None,
    research=False,
    joint=None,
    replay=None,
    tuning=None,
    receiver=None,
    feedback=None,
):
    require(SOCKET.is_socket(), MESSAGE)
    require(controller in ("pursuit", "thu", "lqt", "map", "lqt_ilc"), "未知试验控制器")
    contact = {
        "native": "",
        "footprint": "TireCPMod.Kind = PIXPlane 1\n",
        "section": "TireCPMod.Kind = PIXSection 1\n",
    }[surface]
    v = (car.VARIANTS | car.HOLDOUT | car.COMPLIANCE)[variant]
    require(
        tuning is None or (replay is not None and replay[1]), "底盘响应试验需要受保护的观测回放"
    )
    require((lut is not None) == (controller == "map"), "转向表选择不匹配")
    lut = [1.0] * 20 if lut is None else lut
    require(len(lut) == 20 and all(0.8 <= float(k) <= 1.2 for k in lut), "无效转向表")
    table = "constexpr double steering_map[20]={" + ",".join(str(float(k)) for k in lut) + "};\n"
    flags = dict(
        bench_only=reference is None,
        research=research,
        use_map=controller == "map",
        long_preview=long_preview,
        predictive=controller.startswith("lqt"),
        error_cap=controller == "thu",
        learning=controller.endswith("ilc"),
        observation_stress=stress,
    )

    files = {
        "native.py": "native.py",
        "pix_vehicle.py": "pix_vehicle.py",
        "driver.cpp": "pix_driver.cpp",
        "pix_reference.h": "pix_reference.h",
        "plant.py": "pix_plant.py",
    }
    if feedback is not None:
        require(
            replay is None and tuning is None and receiver is None and joint is not None
            and reference is not None and research and not stress and controller=="lqt"
            and surface=="native" and long_preview and variant in ("combined", "nominal"),
            "传感器闭环禁止加载历史观测或理想反馈",
        )
    if receiver is not None:
        require(
            replay is not None
            and replay[:2] == (2, True)
            and tuning
            and tuning.get("spatial")
            and tuning.get("telemetry")
            and tuning.get("selection"),
            "接收机试验需要按里程采样的受保护平面 EKF",
        )
        meta, config = receiver
        require(
            type(meta["screen"]) is bool and hashlib.sha256(config).hexdigest() == meta["sha256"],
            "接收机参数与计划不符",
        )
        files["pix_gnss.h"] = "pix_gnss.h"
    if replay is not None:
        mode, guard, observations = replay
        require(
            research
            and joint is not None
            and controller == "lqt"
            and not stress
            and mode in range(1, 9)
            and type(guard) is bool
            and observations,
            "观测回放仅允许联合路面 LQT 仿真",
        )
        files["pix_observer.h"] = "pix_observer.h"
        if tuning is not None and tuning.get("selection") is not None:
            files["pix_selection.h"] = "pix_selection.h"
        files[FILTER.name] = FILTER.name
    items = {k: (FILTER if f == FILTER.name else HERE / f).read_bytes() for k, f in files.items()}
    if frozen is not None:
        for k, f in files.items():
            require(hashlib.sha256(items[k]).hexdigest() == frozen[f], "试验期间输入变化 " + f)
    items.update(
        Vehicle=car.vehicle(v).encode(),
        Tire=(car.tire(v) + contact).encode(),
        **{
            "spec.h": (
                car.header(v)
                + table
                + "".join(f"constexpr bool {k}={str(val).lower()};\n" for k, val in flags.items())
            ).encode()
        },
    )
    if feedback is not None:
        items["spec.h"] += b"#define PIX_SENSOR_LOOP 1\n"
    if replay is not None:
        if tuning is not None:
            items["spec.h"] += car.performance_header(**tuning).encode()
        if receiver is not None:
            items["gnss_config.h"] = config
            items["spec.h"] += f"#define PIX_RECEIVER {2 if meta['screen'] else 1}\n".encode()
        items["spec.h"] += (
            f"#define PIX_REPLAY 1\nconstexpr int scenario={mode};\n"
            f"constexpr bool protected_mode={str(guard).lower()};\n"
        ).encode()
        items["observations"] = observations
    if joint is not None:
        require(
            reference is not None and surface == "native" and research, "联合路面只允许原生接触试验"
        )
        items["joint.gz"] = joint
    if reference is not None:
        from .pix_course import decode

        decode(reference, learning=flags["learning"])
        items["reference.csv"] = reference
    payload = canonical({k: b.hex() for k, b in items.items()}) + b"\n"
    require(len(payload) < 12000000, "车模载荷过大")
    digest = hashlib.sha256(payload).hexdigest()
    ARCHIVE.mkdir(parents=True, exist_ok=True)
    dest = Path(tempfile.mkdtemp(prefix=variant + "-", dir=ARCHIVE))
    for k in ("Vehicle", "Tire", "spec.h"):
        (dest / k).write_bytes(items[k])
    if reference is not None:
        (dest / "reference.csv").write_bytes(reference)
    (dest / "inputs.json").write_text(
        json.dumps(
            dict(
                bundle=digest,
                variant=variant,
                inputs={k: hashlib.sha256(b).hexdigest() for k, b in items.items()},
            ),
            indent=2,
        )
    )
    print(dest, flush=True, file=sys.stderr)
    if feedback is not None:
        from .pix_live import deploy
        deploy(dest, payload, feedback)
        return dest
    with (dest / "response").open("wb") as f, (dest / "errors.txt").open("wb") as err:
        try:
            p = subprocess.run(
                launch("pix", digest), input=payload, stdout=f, stderr=err, timeout=395
            )
        except subprocess.TimeoutExpired:
            require(False, "B1 仿真超时，保留记录 " + str(dest))
    extract_trace(dest, p.returncode)
    return dest


def experiment(mode, *, sensor_case=None, max_kmh=None, svo=None, reference=None, alignment=None, roles=False,
               mip_camera=None, visual_map=None, station_m=None, lateral_m=None, yaw_deg=None, baseline_m=None, appearance=None):
    require(mip_camera is None or mode == "sensors", "--mip-camera 只用于传感器闭环")
    require(sensor_case is None or mode == "sensors", "--case 只用于传感器闭环")
    require(max_kmh is None or mode in ("sensors", "prepare", "compare"),
            "--max-kmh 只用于 sensors、prepare 和 compare")
    require(mode == "camera" or all(x is None for x in (visual_map, station_m, lateral_m, yaw_deg, baseline_m, appearance)),
            "视觉地图和相机位姿参数仅限 camera 离线取景")
    if mode == "zed-shadow":
        from .pix_zed import study

        return study(ARCHIVE, svo, reference, alignment, roles=roles)
    require(svo is None and reference is None and alignment is None and not roles,
            "相机、对照和标定参数仅限 zed-shadow 离线旁路")
    if mode == "camera":
        require(visual_map is not None and station_m is not None, "camera 需要 --visual-map 和 --station-m")
        try:
            from .pix_camera import export
            return export(ARCHIVE, visual_map, station_m, lateral_m or 0., yaw_deg or 0., baseline_m, appearance)
        except ImportError as exc:
            from autoracer.common import Invalid
            raise Invalid("camera 需要系统 NumPy、SciPy 和 OpenCV") from exc
    require(max_kmh is None or type(max_kmh) is int and 10 <= max_kmh <= 60,
            "车速上限须为 10–60 km/h 的整数")
    try:
        import numpy as np

        from .pix_course import HASHES, ROUTE_FORMAT, decode, encode, references
    except ImportError as exc:
        from autoracer.common import Invalid

        raise Invalid("车模试验需要系统 NumPy 和 SciPy") from exc
    if mode in ("prepare", "compare"):
        require(max_kmh in (None, 54, 60), "路线对照使用 60 km/h 或旧版 54 km/h")
        if max_kmh != 54:
            from .pix_live import compare

            return compare(prepare_only=mode == "prepare")
    if mode == "sensors":
        from .pix_live import COMPARISON, study

        require(sensor_case not in COMPARISON or sensor_case == "pace" or max_kmh in (None, 60),
                "清华适配和交叉工况限速 60 km/h，旧版四组复验使用 compare --max-kmh 54")

        return study(sensor_case or "race", max_kmh=60 if max_kmh is None else max_kmh,
                     **({"mip_camera":mip_camera} if mip_camera is not None else {}))
    if mode in ("gnss", "gnss-loop"):
        from .pix_gnss import study

        return study(closed=mode == "gnss-loop")
    if mode == "sensor-replay":
        from .pix_localization import sensor_campaign

        return sensor_campaign()
    if mode in ("localization", "reliability"):
        from .pix_localization import campaign

        return campaign(road=mode == "reliability")
    if mode == "performance":
        require(SOCKET.is_socket(), MESSAGE)
        from .pix_performance import campaign

        return campaign()
    if mode in ("robust", "boundaries"):
        require(SOCKET.is_socket(), MESSAGE)
        from .pix_resilience import campaign
        from .pix_surface import reconstruct

        assets = reconstruct(ARCHIVE, refine=True)
        if mode == "boundaries":
            from .pix_edges import prepare

            return campaign(assets, boundaries=prepare(assets))
        return campaign(assets)
    rebuild = mode == "rebuild"
    study = mode in ("methods", "holdout", "rebuild")
    if rebuild:
        require(SOCKET.is_socket(), MESSAGE)
        from .pix_surface import reconstruct

        reconstruction = reconstruct(ARCHIVE)
    if mode == "bench":
        stats, matches, refs = {}, None, {}
    else:
        a, e, stats, matches, refs = references()
    if mode in ("adaptive", "preview"):
        from .pix_course import adaptive

        refs = {"load_ours": adaptive(a, a[:, 8]), "load_thu": adaptive(a, refs["thu_speed"][:, 2])}
    if mode == "steering":
        # Retain both fixed speed tables. The original short preview + ours
        # under combined perturbations was already included in the sweep.
        refs = {
            "base_thu": refs["thu_speed"],
            "long_thu": refs["thu_speed"],
            "long_ours": refs["ours"],
        }
    if mode == "guard":
        from .pix_course import profile

        refs = {
            "guard": profile(a, a[:, 1:3], a[:, 8], lateral=2.5, braking=1.40, acceleration=1.45)
        }
    methods = {}
    if study:
        from .pix_course import envelope, learned_correction, racing_line, steering_map
        from .pix_score import evaluate, load

        road = envelope(a, racing_line(a, e), lateral=4.1)
        methods = {
            "predict": ("lqt", "native"),
            "learn": ("lqt_ilc", "native"),
            "interp": ("lqt", "section"),
            "interp_learn": ("lqt_ilc", "section"),
        }
        if rebuild:
            methods = {k: ("lqt", "native") for k in ("original", "joint")}
        if mode == "methods":
            methods.update(
                follow=("pursuit", "native"),
                map=("map", "native"),
                thu=("thu", "native"),
                no_line=("lqt", "native"),
            )
        refs = {k: road for k in methods}
        if mode == "methods":
            refs["no_line"] = envelope(a, a[:, 1:3], lateral=4.1)
    ARCHIVE.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=mode + "-series-", dir=ARCHIVE))
    print(out, flush=True, file=sys.stderr)
    cases = {
        "bench": [("nominal", "pad")],
        "compare": [("nominal", key) for key in refs],
        "sweep": [(key, "ours") for key in car.VARIANTS],
        "preview": [(v, k) for k in refs for v in ("combined", "nominal")],
        "adaptive": [(v, k) for k in refs for v in ("combined", "nominal")],
        "steering": [("combined", k) for k in refs],
        "guard": [("combined", "guard"), ("nominal", "guard")],
        "prepare": [],
        "methods": [(v, k) for k in methods for v in ("nominal", "combined")],
        "holdout": [("nominal", "predict")] + [(v, k) for v in car.HOLDOUT for k in methods],
        "rebuild": [
            (v, k) for v in ("nominal", "combined", *car.HOLDOUT, "nominal") for k in methods
        ],
    }[mode]
    plan = dict(
        assets={p.name: h for p, h in HASHES.items()} if matches is not None else {},
        model_variants={k: vars(v) for k, v in car.VARIANTS.items()},
        source={
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in HERE.iterdir()
            if p.suffix in (".py", ".cpp", ".h")
        },
        mode=mode,
        route_format=ROUTE_FORMAT,
        alignment=stats,
        cases=cases,
        road=car.ROAD_HASH if matches is not None else "DrivingDynamicsArea_mu1",
        profiles={k: hashlib.sha256(encode(r)).hexdigest() for k, r in refs.items()},
    )
    if study:
        plan["model_variants"].update({k: vars(v) for k, v in car.HOLDOUT.items()})
        plan.update(methods=methods, stress=["drift"], goal_s=970.838)
        plan["assets"][car.ROAD] = car.ROAD_HASH
        if rebuild:
            from .pix_surface import ROAD

            raw = (reconstruction / ROAD).read_bytes()
            joint = gzip.compress(raw, compresslevel=5, mtime=0)
            (out / ROAD).write_bytes(raw)
            plan.update(
                reconstruction=reconstruction.name,
                joint_sha256=hashlib.sha256(raw).hexdigest(),
                payload_sha256=hashlib.sha256(joint).hexdigest(),
            )
        else:
            for key in ("learn", "interp_learn"):
                plan["profiles"].pop(key)
    (out / "plan.json").write_text(json.dumps(plan, indent=2))
    if matches is not None:
        np.savetxt(
            out / "alignment.csv",
            matches,
            fmt="%.7f",
            delimiter=",",
            comments="",
            header="s,source_s,offset,heading_error,trusted,raw_margin,adapted_offset,adapted_margin",
        )
    for key, r in refs.items():
        if key in plan["profiles"]:
            (out / (key + ".csv")).write_bytes(encode(r))
    for variant, key in cases:
        print("CASE", variant, key, flush=True, file=sys.stderr)
        controller, surface = methods.get(key, ("pursuit", "native"))
        dest = trial(
            variant,
            None if key == "pad" else encode(refs[key]),
            plan["source"],
            study or mode == "preview" or key.startswith("long_"),
            controller=controller,
            surface=surface,
            stress=variant == "drift",
            research=study,
            joint=joint if key == "joint" else None,
            lut=plan.get("steering_map") if controller == "map" else None,
        )
        with (out / "runs.txt").open("a") as log:
            print(variant, key, dest.name, file=log)
        if study and (variant, key) == ("nominal", "predict"):
            # Train only on the first nominal trajectory. Freeze both learned
            # methods before running any comparison or unseen vehicle.
            q = load(dest, variant, plan["profiles"][key])
            base = decode((out / (key + ".csv")).read_bytes())
            metrics, _ = evaluate(a, e, stats["gates_s_m"], base, q)
            require(metrics["finished"], "学习样本未完赛")
            learned = learned_correction(a, base, q)
            for target in ("learn", "interp_learn"):
                refs[target] = learned
                (out / (target + ".csv")).write_bytes(encode(learned))
                plan["profiles"][target] = hashlib.sha256(encode(learned)).hexdigest()
            plan["training"] = dict(
                run=dest.name,
                states_sha256=hashlib.sha256((dest / "states.txt").read_bytes()).hexdigest(),
            )
            plan["steering_map"] = steering_map(q)
            (out / "plan.json").write_text(json.dumps(plan, indent=2))
    result = dict(diagnostic=str(out), mode=mode, raw_eligible=stats.get("raw_eligible"))
    if cases:
        from .pix_score import review

        summary = review(out)
        result.update(
            planned=len(cases),
            finished=sum(r.get("finished", r["passed"]) for r in summary["results"]),
            passed=summary["passed"],
            report=str(out / ("summary.json" if mode == "bench" else "report.html")),
        )
        if rebuild:
            from .pix_scene import replay

            viewer = replay(reconstruction, out, summary)
            result.update(
                assets=str(reconstruction),
                by_road=summary["by_road"],
                candidate_passed=summary["candidate_passed"],
                viewer=str(viewer) if viewer else None,
            )
    return result


def shadow(out):
    """Replay the same sensor estimates on archived static paths. No plant or actuation."""
    import io

    import numpy as np

    from .pix_cloud import digest, save
    from .pix_sensors import packets
    from .pix_course import ROUTE_FORMAT, archived_csv

    src = HERE.parents[1] / "tests/tm99_control.cpp"
    series = {
        "methods-series-vuo40vel": (
            "f586eacd4fbaf8cbcac80e12e7d8e79764908e9c7be863cc38e3a7145fa0cdf2",
            ("follow", "predict", "learn", "map", "thu", "no_line", "interp", "interp_learn"),
        ),
        "compare-series-1fkwvd_0": (
            "4604777e7346b5afb3d0cd646b55339dafa9bf705be933c98d31db68c497f2d8",
            ("ours", "thu_speed", "thu_adapted", "thu_geometry"),
        ),
        "preview-series-z8m8jdtt": (
            "9e34863aa9fee5123ab40ae10c30902732e15813378e2a571d304905d99e2a60",
            ("load_ours", "load_thu"),
        ),
        "guard-series-eki4iilm": (
            "f1ebe74f8384b64a5d5f872bc95416e8c56a7e9fdf0d9c9179e9062eb0baa7ee",
            ("guard",),
        ),
    }
    production = out / "commands"
    production.mkdir()
    obs = packets(out)
    estimate = np.load(out / "hybrid.npy")
    require(
        estimate.shape == (*obs.shape[:2], 4)
        and np.isfinite(estimate).all()
        and np.isin(estimate[:, :, 3], [0, 1]).all(),
        "missing hybrid estimates",
    )
    poses = estimate.reshape(-1, 4)
    cmd = np.c_[
        np.tile(np.arange(1100), len(obs)), poses[:, :3], obs[:, :, :2].reshape(-1, 2), poses[:, 3]
    ]
    payload = io.BytesIO()
    np.savetxt(payload, cmd, fmt="%.17g")
    save(
        production / "plan.json",
        dict(
            series=series,
            route_format=ROUTE_FORMAT,
            estimate=digest(out / "hybrid.npy"),
            observations=digest(out / "packets.npy"),
            sources={p.name: digest(p) for p in [HERE / "pix_control.h", HERE / "pix_reference.h", HERE / "pix_course.py", src, Path(__file__)]},
        ),
    )
    stats = {}
    with tempfile.TemporaryDirectory(dir=out) as tmp:
        exe = Path(tmp).resolve() / "controller"
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I",
                str(HERE),
                str(src),
                "-o",
                str(exe),
            ],
            check=True,
        )
        for group, (sha, keys) in series.items():
            folder = out.parent / group
            require(digest(folder / "plan.json") == sha, "wrong static plan")
            meta = json.loads((folder / "plan.json").read_text())
            for key in keys:
                mode = meta.get("methods", {}).get(key, ["pursuit"])[0]
                route = Path(tmp) / "reference.csv"
                route.write_bytes(archived_csv(folder / key, meta["profiles"][key],
                                               learning=mode.endswith("ilc")))
                tab = meta["steering_map"] if mode == "map" else [1] * 20
                flags = (
                    mode.startswith("lqt"),
                    mode.endswith("ilc"),
                    mode == "thu",
                    mode == "map",
                    group.startswith(("methods", "preview")),
                    group.startswith("methods"),
                )
                args = [
                    "bwrap",
                    "--unshare-all",
                    "--die-with-parent",
                    "--clearenv",
                    "--ro-bind",
                    "/usr",
                    "/usr",
                    "--ro-bind",
                    "/lib",
                    "/lib",
                    "--ro-bind",
                    str(exe),
                    "/controller",
                    "--ro-bind",
                    str(route.resolve()),
                    "/reference.csv",
                    "--chdir",
                    "/",
                    "/controller",
                    *map(str, map(int, flags)),
                ]
                raw = subprocess.check_output(
                    args, input=(" ".join(map(str, tab)) + "\n").encode() + payload.getvalue()
                )
                q = np.loadtxt(io.BytesIO(raw)).reshape(estimate.shape)
                require(
                    np.isfinite(q).all()
                    and np.all((q[:, :, 0] >= 0) & (q[:, :, 0] <= 0.442))
                    and np.all((q[:, :, 1] >= 0) & (q[:, :, 1] <= 1))
                    and np.max(abs(q[:, :, 2])) <= 0.32
                    and not (q[:, :, 0] * q[:, :, 1]).any(),
                    "invalid control output",
                )
                stop = estimate[:, :, 3] > 0
                violations = stop & ((q[:, :, 0] != 0) | (q[:, :, 1] <= 0))
                np.save(production / (key + ".npy"), q)
                stats[key] = dict(
                    mode=mode,
                    windows=len(q),
                    control_steps=int(q.size // 4),
                    route_lost=int(q[:, :, 3].any(axis=1).sum()),
                    stop_ticks=int(stop.sum()),
                    missing_brake=int(violations.sum()),
                    curvature_limit_ticks=int((abs(q[:, :, 2]) >= 0.32).sum()),
                    sha256=digest(production / (key + ".npy")),
                )
    save(
        production / "summary.json",
        dict(
            scope="command-only, no vehicle response or closed-loop evidence",
            shared_inputs="hybrid estimate, ICP speed, gyro, no steering feedback",
            methods=stats,
        ),
    )
    return stats
