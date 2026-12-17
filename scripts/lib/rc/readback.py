"""Read and compare one parameter file using the selected ROS distribution."""
import math
import sys
from pathlib import Path

import rclpy
import yaml
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python


def parameters(path):
    document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(document, dict):
        raise ValueError("parameter document must be a mapping")
    for entry in document.values():
        if isinstance(entry, dict) and isinstance(entry.get("ros__parameters"), dict):
            return entry["ros__parameters"]
    raise ValueError("missing ros__parameters")


def flatten(value, prefix=""):
    result = {}
    for key, child in value.items():
        name = f"{prefix}.{key}" if prefix else str(key)
        if isinstance(child, dict):
            result.update(flatten(child, name))
        else:
            result[name] = child
    return result


def equal(expected, actual):
    if isinstance(expected, bool) or isinstance(actual, bool):
        return expected is actual
    if isinstance(expected, (int, float)) and isinstance(actual, (int, float)):
        return math.isfinite(float(expected)) and math.isfinite(float(actual)) and math.isclose(
            float(expected), float(actual), rel_tol=1.0e-9, abs_tol=1.0e-9
        )
    if isinstance(expected, list) and isinstance(actual, list):
        return len(expected) == len(actual) and all(equal(a, b) for a, b in zip(expected, actual))
    return expected == actual


expected = flatten(parameters(sys.argv[1]))
if not expected:
    raise SystemExit("expected parameter file is empty")
node_name = sys.argv[3]
service = node_name + "/get_parameters"
timeout = float(sys.argv[4])
rclpy.init(args=[])
node = rclpy.create_node("rc_parameter_readback", start_parameter_services=False, enable_rosout=False)
try:
    client = node.create_client(GetParameters, service)
    if not client.wait_for_service(timeout_sec=timeout):
        raise SystemExit(f"{service} 服务未发现（{timeout:g}s）")
    future = client.call_async(GetParameters.Request(names=list(expected)))
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise SystemExit(f"{service} 未响应（{timeout:g}s）")
    values = future.result().values
    if len(values) != len(expected):
        raise SystemExit(f"{service} 返回 {len(values)} 项，要求 {len(expected)} 项")
    actual = dict(zip(expected, (parameter_value_to_python(value) for value in values)))
finally:
    node.destroy_node()
    rclpy.shutdown()
Path(sys.argv[2]).write_text(yaml.safe_dump({node_name: {"ros__parameters": actual}}), encoding="utf-8")
differences = [
    f"{name} 期望 {value!r}，实际 {actual[name]!r}"
    for name, value in expected.items() if actual[name] is None or not equal(value, actual[name])
]
if differences:
    print("mismatch: " + ", ".join(differences[:8]), file=sys.stderr)
    raise SystemExit(1)
