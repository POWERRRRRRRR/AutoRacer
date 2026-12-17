"""Historical fixed-route v1 audit. Ignore free text and all original source paths."""
import re
from pathlib import Path

from .bag import observed_counts
from .experiments import EPISODE
from .common import canonical, digest, file_hash, identifier, local, parse, require

MANIFEST = "manifests/session_manifest.json"
MODES = ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion")


def classify(doc):
    require(isinstance(doc, dict), "invalid manifest")
    require(doc.get("kind") == "fixed_route_episode", "unknown kind")
    version = doc.get("schema_version")
    require(type(version) is int and version == 1, "unsupported schema_version")
    rec = doc.get("recording")
    require(isinstance(rec, dict), "missing recording")
    for obj, key, choices in [
        (doc, "status", ("OPEN", "CLOSED")),
        (rec, "status", ("NOT_STARTED", "COMPLETE", "INCOMPLETE", "FAILED")),
        (doc, "run_outcome", ("not_started", "finished", "runtime_fault", "cancelled")),
    ]:
        require(key in obj, "missing " + key)
        require(obj[key] in choices, "unknown " + key)
    closed = doc["status"] == "CLOSED" and rec["status"] == "COMPLETE"
    if closed and doc["run_outcome"] == "finished":
        use = "check_window"
    elif closed and doc["run_outcome"] == "runtime_fault":
        use = "diagnostics_only"
    else:
        use = "no_complete_window"
    return dict(session=doc["status"], recording=rec["status"],
                outcome=doc["run_outcome"], use=use)


def _verify(root, entries, key, prefix):
    seen = set()
    for entry in entries:
        name = entry[key]
        require(name.startswith(prefix) and name not in seen, "unexpected or duplicate path")
        seen.add(name)
        path = local(root, name)
        require(file_hash(path) == entry["sha256"], "file hash mismatch")
        if "size_bytes" in entry:
            require(entry["size_bytes"] == path.stat().st_size, "file size mismatch")
    return seen


def recorded_avoidance(root, doc, inputs):
    """Historical recordings without a mode do not demonstrate that avoidance was off."""
    if "avoidance_mode" not in doc:
        return None
    mode = doc["avoidance_mode"]
    require(mode in ("off", "shadow", "enabled"), "unknown recorded avoidance")
    if mode != "off":
        folder = "manifests/config_snapshot/maps/" + doc["map_id"] + "/"
        release, contract = folder + "release_manifest.json", folder + "indoor_perception.json"
        require({release, contract} <= inputs, "missing recorded perception contract")
        publication = parse(local(root, release).read_bytes())
        require(publication.get("map_id") == doc["map_id"]
                and publication.get("status") == "PASS" and publication.get("publication_status") == "PUBLISHED"
                and publication.get("perception_contract_sha256") == file_hash(local(root, contract)),
                "unbound recorded perception contract")
    return mode


def audit(root):
    root = Path(root)
    raw = local(root, MANIFEST).read_bytes()
    doc = parse(raw)
    result = classify(doc)
    from .lifecycle import summarize, tracked
    if tracked(root, doc):
        evidence = summarize(root, doc)
        require(evidence is not None and (result["use"] != "check_window" or evidence["status"] == "completed"),
                "当前会话没有完整的运行与清理证据")
    require(doc.get("credentials_recorded") is False, "privacy status not clear")
    require(doc["episode_id"] == root.name and
            EPISODE.fullmatch(root.name), "episode identity")
    require(identifier(doc["map_id"]) and doc["localization_mode"] in MODES, "map or mode")
    profile = doc["profile"]
    require(profile["schema_version"] == 2 and profile["kind"] ==
            "autoracer_rc_resolved_runtime_profile", "unsupported profile")
    head, firmware = doc["product"]["head"], profile["firmware_contract"]["commit"]
    product = doc["product"]
    require(isinstance(firmware, str) and re.fullmatch("[a-f0-9]{40}", firmware), "firmware version")
    if head is None or "source_sha256" in product:
        require(product.get("source_index") == "manifests/product_sources.json", "missing source index")
        index_raw = local(root, product["source_index"]).read_bytes()
        index = parse(index_raw)
        require(isinstance(index, dict) and index and index_raw == canonical(index)
                and digest(index_raw) == product.get("source_sha256")
                and all(isinstance(h, str) and re.fullmatch("[a-f0-9]{64}", h) for h in index.values()),
                "source identity mismatch")
    require(head is None or (isinstance(head, str) and re.fullmatch("[a-f0-9]{40}", head)), "version")
    require(identifier(profile["profile_id"]), "invalid profile ID")
    require(doc["resolved_profile"].startswith("session/"), "profile location")
    resolved = local(root, doc["resolved_profile"])
    require(file_hash(resolved) == doc["resolved_profile_sha256"] and
            parse(resolved.read_bytes()) == profile, "resolved profile mismatch")
    inputs = _verify(root, doc["inputs"], "snapshot", "manifests/config_snapshot/")
    require(inputs, "no snapshots")
    result["avoidance"] = recorded_avoidance(root, doc, inputs)
    require("manifests/config_snapshot/courses/" + doc["map_id"] + "/manifest.json" in inputs,
            "missing course snapshot")
    _verify(resolved.parent, profile["outputs"].values(), "path", "")
    rec = doc["recording"]
    require(isinstance(doc["requested_topics"], list), "requested_topics")
    requested = len(doc["requested_topics"])
    n = None
    verified = None
    written = None
    missing = None
    if rec["status"] == "COMPLETE":
        require(rec.get("exit_code") == 0 and rec.get("forced") is False
                and not rec.get("validation_error") and not rec.get("fault")
                and not rec.get("missing_run_topics"), "recording validation failed")
        files = _verify(root, rec["files"], "path", "raw/rosbag2/")
        require(all(re.fullmatch(r"raw/rosbag2/(metadata[.]yaml|rosbag2_[0-9]+[.]db3(-shm|-wal)?)", x)
                    for x in files), "unexpected database name")
        require(any(x.endswith(".db3") for x in files), "no sealed database")
        n = rec["message_count"]
        require(type(n) is int and n > 0 and n == sum(t["count"] for t in rec["topics"].values()),
                "recording count")
        require(doc["storage"]["plugin"] == "sqlite3", "unsupported storage")
        counts = observed_counts(root, rec)
        written = len(counts)
        missing = len(set(doc["requested_topics"]) - counts.keys())
        verified = len(files)
    result.update(episode=root.name, manifest_sha256=digest(raw), schema=1,
                  map_id=doc["map_id"], localization=doc["localization_mode"],
                  product_head=head, dirty=head is None or bool(product["status"]),
                  firmware_declared=firmware, profile=profile["profile_id"],
                  resolved_sha256=doc["resolved_profile_sha256"], snapshots=len(inputs),
                  vehicle_family="RC", instance=None, requested_count=requested,
                  declared_messages=n, verified_files=verified, observed_topics=written,
                  requested_without_messages=missing,
                  missing_run_topics_checked="missing_run_topics" in rec,
                  sealed_checksums="match" if verified else "not_sealed",
                  metric_eligible=None if result["use"] == "check_window" else False,
                  execution_authorized=False)
    if "source_sha256" in product:
        result["product_source_sha256"] = product["source_sha256"]
    return result


def checked_document(root, summary):
    raw = local(root, MANIFEST).read_bytes()
    require(digest(raw) == summary["manifest_sha256"], "manifest changed")
    return parse(raw)
