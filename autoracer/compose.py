"""T00. Static preview of synthetic task declarations, never execution."""
from .common import Invalid, canonical, digest, identifier, number, require

FIELDS = set("environment purpose vehicle map course direction localization planner "
             "avoidance controller profile".split())
OUTPUTS = dict(localization="pose", planner="reference", avoidance="candidate",
               controller="request")
SENSORS = {"lidar", "imu", "speed", "gnss", "obstacles"}


def _resolve(doc):
    require(type(doc["schema"]) is int and doc["schema"] == 1, "schema: unsupported")
    require(doc["synthetic"] is True, "synthetic: required")
    q = doc["request"]
    require(set(q) == FIELDS and all(identifier(v) for v in q.values()), "request: fields")
    require(q["environment"] == "offline" and q["purpose"] == "preview", "environment")
    require(q["avoidance"] in ("off", "shadow", "enabled"), "avoidance: invalid mode")
    index = {}
    for group in ("vehicles", "maps", "courses", "profiles", "modules"):
        require(isinstance(doc[group], list), group + ": expected list")
        for item in doc[group]:
            key = item["id"]
            require(identifier(key) and key not in index, group + ": duplicate or invalid ID")
            require(type(item["version"]) is int and item["version"] == 1,
                    group + ": unsupported version")
            index[key] = (group, item)

    def select(field, group):
        tag, item = index.get(q[field], (None, None))
        require(tag == group, field + ": unavailable")
        return item

    car, area, route, profile = (select(k, k + "s") for k in ("vehicle","map","course","profile"))
    require(area["status"] == route["status"] == "published", "asset: unpublished or revoked")
    require(area["id"] == route["map"] and type(route["map_version"]) is int
            and area["version"] == route["map_version"],
            "course.map: binding")
    require(q["direction"] == route["direction"], "course.direction")
    require(area["frame"] in ("geo", "local"), "map.frame")
    require(all(identifier(car[k]) for k in ("model", "reference", "firmware")), "vehicle")
    sensors = set(car["sensors"])
    require(sensors <= SENSORS, "vehicle.sensors")
    modules = {r: select(r, "modules") for r in ("localization", "planner", "controller")}
    if q["avoidance"] != "off":
        candidates = [m for m in doc["modules"] if m["role"] == "avoidance"]
        require(len(candidates) == 1, "avoidance: expected one provider")
        modules["avoidance"] = candidates[0]
    producer = {}
    for role, m in modules.items():
        require(m["role"] == role, role + ": wrong role")
        require(m["output"] not in producer, role + ".output: multiple writers")
        producer[m["output"]] = m
        require(isinstance(m["needs"], list) and all(identifier(k) for k in m["needs"]),
                role + ".needs")
    trajectory = "candidate" if q["avoidance"] == "enabled" else "reference"
    required = {"localization": set(), "planner": {"pose","course"},
                "avoidance": {"reference","pose","obstacles"},
                "controller": {"trajectory","pose","speed"}}
    mode = q["localization"]
    if mode in ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"):
        required["localization"].update(("lidar", "imu", "speed"))
    require(modules["localization"]["needs"], "localization.needs: empty")
    if mode == "ndt_only":
        required["localization"].add("manual_pose")
        require("gnss" not in modules["localization"]["needs"], "ndt_only: unexpected GNSS")
    if mode in ("ndt_gnss_init", "ndt_gnss_fusion"):
        required["localization"].add("gnss")
    order, active, inputs = [], set(), set()

    dependencies = {}

    def visit(m):
        role = m["role"]
        require(role not in active, role + ".needs: cycle")
        if m["id"] in order:
            return
        active.add(role)
        dependencies[m["id"]] = []
        for dep in m["needs"]:
            require(dep != "trajectory" or role == "controller", role + ".needs: trajectory")
            key = trajectory if dep == "trajectory" else dep
            if key in producer:
                dependencies[m["id"]].append(producer[key]["id"])
                visit(producer[key])
            else:
                require(key in sensors | {"course", "manual_pose"}, role + ".needs: missing input")
                inputs.add(key)
                dependencies[m["id"]].append(key)
        active.remove(role)
        order.append(m["id"])

    for role, m in modules.items():
        require(m["output"] == OUTPUTS[role], role + ".output")
        require(required[role] <= set(m["needs"]), role + ".needs: incomplete")
        visit(m)
    require("gnss" not in inputs or area["frame"] == "geo", "map.frame: GNSS needs geo")
    require(not {"candidate", "reference"}.intersection(modules["controller"]["needs"]),
            "controller: bypass")
    limits = {k: car.get(k) for k in ("capability_mps", "approved_mps", "adapter_mps")}
    limits["controller_mps"] = modules["controller"].get("limit_mps")
    target = profile["maximum_mps"]
    require(number(target) and target > 0, "profile.maximum_mps")
    gaps = []
    if car.get("calibration") is None:
        gaps.append("vehicle.calibration")
    else:
        require(identifier(car["calibration"]), "vehicle.calibration")
    for source, value in limits.items():
        if value is None:
            gaps.append(source)
        else:
            require(number(value) and value > 0, source)
            require(target <= value, "profile.maximum_mps exceeds " + source)
    selected = [car, area, route, profile, *modules.values()]
    binding = {"schema": 1, "synthetic": True, "selection": q, "sources": selected}
    return dict(selection=q.copy(), sources={x["id"]: digest(canonical(x)) for x in selected},
                model=car["model"], dependencies=dependencies, order=order, inputs=sorted(inputs), trajectory=trajectory,
                recheck=["reference", "calibration", "geometry", "braking", "performance"],
                speed_limits=limits, maximum_mps=target, missing=gaps,
                status="unknown" if gaps else "match", comparison_allowed=not gaps,
                sha256=digest(canonical(binding)))


def preview(doc):
    try:
        result = _resolve(doc)
    except Invalid as e:
        result = dict(status="conflict", reason=str(e), comparison_allowed=False)
    except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
        result = dict(status="conflict", reason="invalid declaration", comparison_allowed=False)
    return dict(result, synthetic=True, execution_authorized=False)
