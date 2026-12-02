import json
import math
import os
import struct
import subprocess
import sys
import tempfile
import warnings
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DUMP = Path(os.environ.get("ROBONEX_SDK_DUMP", ROOT / "build" / "tests" / "robonex_sdk_dump"))
PYTHON_SDK = Path(os.environ.get("ROBONEX_SDK_PYTHON", ROOT.parent / "robonex_sdk_python"))
if __name__ == "__main__" and not (PYTHON_SDK / "robonex_sdk_py").is_dir():
    print(f"skipped: no robonex_sdk_python at {PYTHON_SDK}; set ROBONEX_SDK_PYTHON")
    sys.exit(77)
sys.path.insert(0, str(PYTHON_SDK))

import can as python_can  # noqa: E402

from robonex_sdk_py.robot import joints as J  # noqa: E402
from robonex_sdk_py.robot.robots import get_robot as robot_hardware  # noqa: E402
from robonex_sdk_py.robot import buses as B  # noqa: E402
from robonex_sdk_py.robot.buses import DEFAULT_BUS_MAP  # noqa: E402
from robonex_sdk_py.robstride import protocol as P  # noqa: E402
from robonex_sdk_py.robstride import specs as S  # noqa: E402
from robonex_sdk_py.robstride.motor import FeedbackHub, Motor  # noqa: E402
from robonex_sdk_py.safety import limits as L  # noqa: E402
from robonex_sdk_py.safety.foot_roll import clip_foot_roll, foot_roll  # noqa: E402
from robonex_sdk_py.sensors import imu as IMU  # noqa: E402

SAMPLES = (-1e3, -60.0, -44.0, -12.57, -1.5, -0.0, 0.0, 1e-9, 0.3, 1.0, 5.0, 12.57, 13.0, 17.0, 44.0, 5000.0, 1e3)
MODEL_NAMES = ("ver3",)
BUS_MAP_FILES = (
    b'{"left_leg": "can9"}', b'{"head": "can7", "right_arm": "vcan0"}', b"{}", b"[]", b"5", b"null", b"{",
    b"\xff\xfe", b'{"head": " "}', b'{"head": ""}', b'{"head": 5}', b'{"tail": "can9"}',
    b'{"head": "can\xc3\xa9"}', b'{"left_leg": "can1", "left_leg": "can2"}',
)
NAN, INF = math.nan, math.inf


def guarded(function):
    try:
        return function()
    except B.BusMapError:
        return "error:BusMapError"
    except KeyError:
        return "error:KeyError"
    except OverflowError:
        return "error:OverflowError"
    except ValueError:
        return "error:ValueError"


class RecordingBus:
    def __init__(self):
        self.sent = []

    def send(self, message):
        self.sent.append(message)

    def recv(self, timeout=None):
        return None


def python_dump():
    out = {}
    arbitration = []
    for comm in (0, 1, 2, 0x11, 0x18, 0x3F):
        for data16 in (0, 0xFD, 0x1234, 0x1FFFF):
            for target in (0, 7, 0xFF, 0x1FF):
                arbitration_id = P.build_arbitration_id(comm, data16, target)
                arbitration.append([arbitration_id, *P.parse_arbitration_id(arbitration_id)])
    codec, clamp = [], []
    for lower, upper in ((-12.57, 12.57), (-44.0, 44.0), (-60.0, 60.0), (0.0, 500.0), (0.0, 5.0), (0.0, 5000.0)):
        for value in SAMPLES:
            for bits in (12, 16):
                codec.append(guarded(lambda: P.float_to_uint(value, lower, upper, bits)))
            clamp.append(guarded(lambda: P.clamp(value, lower, upper)))
        for raw in (0, 1, 2047, 32767, 32768, 65534, 65535):
            codec.append(P.uint_to_float(raw, lower, upper, 16))
    for bad in (math.nan, math.inf, -math.inf):
        codec.append(guarded(lambda: P.float_to_uint(bad, -1.0, 1.0, 16)))
        clamp.append(guarded(lambda: P.clamp(bad, -1.0, 1.0)))
    faults = [P.decode_fault_status_bits(value, model)
              for value in (0, 1, 0x3FF, 0x1FFFF, 0x4000, 0x40)
              for model in (None, "rs00", "rs02", "rs03", "rs05", "rs10p")]
    with warnings.catch_warnings():
        warnings.simplefilter("error", DeprecationWarning)
        try:
            P.decode_fault_bits(1)
            raise AssertionError("decode_fault_bits must warn")
        except DeprecationWarning:
            pass
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", DeprecationWarning)
        assert [P.decode_fault_bits(value, "rs02") for value in (0, 1, 0x3FF)] == [
            P.decode_fault_status_bits(value, "rs02") for value in (0, 1, 0x3FF)]
    feedback_faults = [P.decode_feedback_fault_bits(value) for value in range(0x41)]
    out["protocol"] = {"arbitration": arbitration, "codec": codec, "clamp": clamp, "faults": faults,
                       "feedback_faults": feedback_faults}

    out["specs"] = {
        model: {
            "spec": [spec.name, spec.p_min, spec.p_max, spec.v_min, spec.v_max, spec.t_min, spec.t_max, spec.kp_max,
                     spec.kd_max],
            "armature": S.ARMATURE[model],
            "rated": S.RATED_TORQUE[model],
            "spinning_rated": S.SPINNING_RATED_TORQUE.get(model),
            "peak": S.PEAK_TORQUE[model],
            "no_load": S.NO_LOAD_SPEED[model],
            "velocity_limit": S.VELOCITY_LIMIT[model],
            "limit_current": S.DEFAULT_VELOCITY_LIMIT_CURRENT.get(model),
            "acceleration": S.DEFAULT_VELOCITY_ACCELERATION.get(model),
            "overtemp": P.OVERTEMP_FAULT_C[model],
        }
        for model, spec in S.MOTOR_SPECS.items()
    }
    out["joints"] = [[j.motor_id, j.hardware_name, j.motor_model, j.group, j.lower, j.upper,
                      j.motor_id in J.JOINT_BY_ID] for j in J.ALL_MOTORS]
    out["motor_by_hardware_name"] = [[name, joint.motor_id] for name, joint in J.MOTOR_BY_HARDWARE_NAME.items()]
    out["group_id_ranges"] = [[group, ids.start, ids.stop] for group, ids in J.GROUP_ID_RANGES.items()]
    out["all_channel_motor_ids"] = [[channel, list(ids)] for channel, ids in
                                    J.motor_ids_by_channel(J.ALL_MOTORS, DEFAULT_BUS_MAP).items()]

    robots = {}
    for name in MODEL_NAMES:
        model = robot_hardware(name)
        stops = model.stop_limits
        robots[name] = {
            "motor_ids": list(model.motor_ids),
            "stop_limits": [[motor_id, list(stops[motor_id])] for motor_id in sorted(stops)],
            "foot_roll": {"limit": model.foot_roll.limit, "coeffs": list(model.foot_roll.coeffs),
                          "pairs": [list(pair) for pair in model.foot_roll.pairs]},
        }
    out["robots"] = robots

    limits = {"joint": [], "stop": []}
    for name in MODEL_NAMES:
        for motor_id in range(31):
            for margin in (0.0, 0.05, -0.1, 3.0, NAN, INF, -INF):
                limits["joint"].append(guarded(lambda: list(L.joint_limit_for(motor_id, margin, name))))
                limits["stop"].append(guarded(lambda: list(L.stop_limit_for(motor_id, margin, name))))
            for position in (-3.0, -0.5, 0.0, 0.5, 3.0, NAN, INF, -INF):
                limits["joint"].append(guarded(lambda: L.exceeds_joint_limit(position, motor_id, 0.05, name)))
                limits["stop"].append(guarded(lambda: L.exceeds_stop_limit(position, motor_id, 0.0, name)))
            limits["joint"].append(guarded(lambda: L.exceeds_joint_limit(99.0, motor_id, NAN, name)))
            limits["stop"].append(guarded(lambda: L.exceeds_stop_limit(99.0, motor_id, NAN, name)))
    out["limits"] = limits

    clip = robot_hardware("ver3").foot_roll
    roll = []
    for i in range(17):
        for j in range(17):
            upper = -0.8 + 0.1 * i
            lower = -0.8 + 0.1 * j
            u, l = clip_foot_roll(upper, lower, (-0.646244, 0.496145), (-0.583412, 0.462984), clip.coeffs, clip.limit)
            roll.append([foot_roll(upper, lower, clip.coeffs), float(u), float(l)])
    out["foot_roll"] = roll

    def clipped(upper, lower, upper_range, lower_range, coeffs, limit, iterations=8):
        u, l = clip_foot_roll(upper, lower, upper_range, lower_range, coeffs, limit, iterations)
        return [float(u), float(l)]

    ranges = ((-0.646244, 0.496145), (-0.583412, 0.462984))
    edges = []
    for upper, lower in ((5.0, 5.0), (-5.0, 5.0), (NAN, 0.1), (0.1, INF), (-INF, 0.1), (0.45, 0.45)):
        for limit in (clip.limit, NAN, INF, 0.0, -0.0, -0.1, 1e-12):
            for iterations in (8, 1, 3, 0, -1):
                edges.append(guarded(lambda: clipped(upper, lower, *ranges, clip.coeffs, limit, iterations)))
    edges.append(guarded(lambda: clipped(0.1, 0.1, (NAN, 0.496145), ranges[1], clip.coeffs, clip.limit)))
    bad_coeffs = list(clip.coeffs)
    bad_coeffs[2] = INF
    edges.append(guarded(lambda: clipped(0.1, 0.1, *ranges, tuple(bad_coeffs), clip.limit)))
    out["foot_roll_edges"] = edges

    bus_maps = []
    saved = os.environ.get(B.BUS_MAP_ENV)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "bus_map.json"

        def load():
            B.bus_map.cache_clear()
            return guarded(lambda: [[group, channel] for group, channel in sorted(B.bus_map().items())])

        os.environ[B.BUS_MAP_ENV] = str(Path(directory) / "missing.json")
        bus_maps.append(load())
        os.environ[B.BUS_MAP_ENV] = str(path)
        for content in BUS_MAP_FILES:
            path.write_bytes(content)
            bus_maps.append(load())
    if saved is None:
        os.environ.pop(B.BUS_MAP_ENV, None)
    else:
        os.environ[B.BUS_MAP_ENV] = saved
    B.bus_map.cache_clear()
    out["bus_maps"] = bus_maps

    motors = {}
    for model in S.MOTOR_SPECS:
        bus = RecordingBus()
        motor = Motor(bus, 5, model)
        calls = []

        def record(function):
            bus.sent.clear()

            def run():
                function()
                return "ok"
            result = guarded(run)
            frames = [{"id": message.arbitration_id, "data": list(bytes(message.data))} for message in bus.sent]
            calls.append([result, frames])

        record(motor.enable)
        record(lambda: motor.stop(False))
        record(lambda: motor.stop(True))
        for pos in (-20.0, -1.0, 0.0, 0.37, 20.0):
            for kp in (0.0, 40.0, 1e4):
                record(lambda: motor.control(pos, pos * 2.0, kp, kp / 20.0, pos))
        record(lambda: motor.control(math.nan, 0.0, 1.0, 1.0))
        record(lambda: motor.write_parameter_u8(0x7005, 2))
        record(lambda: motor.write_parameter_u16(0x7026, 0xBEEF))
        record(lambda: motor.write_parameter_f32(0x700B, 12.345678901))
        record(lambda: motor.write_parameter_f32(0x700B, 1e40))
        record(lambda: motor.write_parameter_f32(0x700B, math.inf))
        record(lambda: motor.set_active_report(True))
        record(lambda: motor.set_active_report(False))
        record(motor.write_run_mode_operation)
        feedback = []
        for data in (bytes(8), bytes([0x80, 0, 0x7F, 0xFF, 0x12, 0x34, 0x01, 0x90]), bytes([0xFF] * 8)):
            for data16 in (0x0005, 0x3F05, 0xC105, 0xFFFF):
                result = motor.ingest_feedback(data, data16=data16, now=1.5)
                feedback.append([*result, motor.last_mode_status])
        short_frames = []
        payload = bytes([0x80, 0x01, 0x7F, 0xFF, 0x12, 0x34, 0x01, 0x90])
        for dlc in range(9):
            fresh = Motor(bus, 5, model)
            hub = FeedbackHub(bus, [fresh])
            message = SimpleNamespace(arbitration_id=P.build_arbitration_id(P.COMM_FEEDBACK, 0x0105, P.HOST_ID),
                                      data=payload[:dlc], is_extended_id=True)
            result = fresh.ingest_feedback(payload[:dlc], data16=0x0105, now=2.5)
            routed = hub.route(message, 3.5)
            short_frames.append([None if result is None else [result[0], result[1], result[5]],
                                 None if routed is None else routed.motor_id, fresh.last_feedback_time])
        motors[model] = {"calls": calls, "feedback": feedback, "short_frames": short_frames}
    out["motors"] = motors

    def construct(motor_id):
        Motor(RecordingBus(), motor_id, "rs02")
        return "ok"

    out["motor_ids"] = [guarded(lambda: construct(motor_id)) for motor_id in (-1, 0, 1, 5, 0xFE, 0xFF, 261)]
    out["can_bitrate"] = B.CAN_BITRATE
    out["imu"] = [IMU.DEFAULT_IMU_PORT, IMU.DEFAULT_IMU_BAUDRATE, IMU.MOUNT_ROLL_DEG, list(IMU.EXPECTED_UPRIGHT_GRAVITY)]
    return out


def diff(a, b, path="$"):
    if isinstance(a, dict) and isinstance(b, dict):
        if set(a) != set(b):
            return [f"{path}: keys {sorted(set(a) ^ set(b))}"]
        return [d for key in a for d in diff(a[key], b[key], f"{path}.{key}")]
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return [f"{path}: length {len(a)} != {len(b)}"]
        return [d for index, (x, y) in enumerate(zip(a, b)) for d in diff(x, y, f"{path}[{index}]")]
    if isinstance(a, bool) or isinstance(b, bool):
        return [] if a is b else [f"{path}: {a!r} != {b!r}"]
    if isinstance(a, (int, float)) or isinstance(b, (int, float)):
        if type(a) is not type(b):
            return [f"{path}: {type(a).__name__} {a!r} != {type(b).__name__} {b!r}"]
        if isinstance(a, float):
            if math.isnan(a) and math.isnan(b):
                return []
            return [] if struct.pack("<d", a) == struct.pack("<d", b) else [f"{path}: {a!r} != {b!r}"]
        return [] if a == b else [f"{path}: {a!r} != {b!r}"]
    return [] if a == b else [f"{path}: {a!r} != {b!r}"]


def test_cpp_matches_python():
    assert DUMP.is_file(), f"build the dump tool first: {DUMP}"
    cpp = json.loads(subprocess.run([str(DUMP)], check=True, capture_output=True, text=True).stdout)
    python = json.loads(json.dumps(python_dump()))
    differences = diff(python, cpp)
    assert not differences, "\n".join(differences[:40])


if __name__ == "__main__":
    test_cpp_matches_python()
    print("C++ and Python agree")
