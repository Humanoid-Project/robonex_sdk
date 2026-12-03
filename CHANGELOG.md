# Changelog

## Versioning

| Change | Bump |
| --- | --- |
| New robot generation (Ver.3 → Ver.4) | Major |
| New constant or function | Minor |
| Changed physical value — joint or stop limits, motor specs, foot-roll clip | Minor |
| Removed or renamed public name, after one minor release that marks it `[[deprecated]]` | Minor |
| Bug fix, no behavior change | Patch |

The major version is the robot generation, and each major holds only that generation: 3.x serves Ver.3 alone. An older robot uses the last release of its own major (Ver.2: `v2.8.0`); old models and their data are kept in robonex-description, not in the SDK. A physical value breaks no API
but changes how the real robot moves, so it is never a patch.

Bump `project(... VERSION ...)` in `CMakeLists.txt` in the same commit as the tag.

<br>

## 3.5.0 — 2026-12-03

**RS10P (IDs 17 / 22, shoulder roll) MIT gain ranges: kp 0–500 → 0–5000, kd 0–5 → 0–100.**

`motor_spec("rs10p")` encoded kp and kd over the RS02 ranges, so the motor applied about 10× the commanded kp. Bench decode on ID 22
(2026-12-03, arm attached): applied kp / commanded kp 9.22 and 9.79 in two step runs; kd sweep 22–25× the commanded kd,
which rules out 0–5 and fits 0–100 (the newer RobStride manual). Other motor models are unchanged.

<br>

## 3.4.0 — 2026-12-03

**Arm and neck joint limits from the 2026-12-03 bench scans (user decisions), the wrist hardware name that matches the
robot model, and two constants. Leg limits, motor specs and gains are unchanged.**

Changed values (`auxiliary_joints()`, degrees; right arm = left arm mirrored):

| ID | Joint | 3.3.0 | 3.4.0 |
| --- | --- | --- | --- |
| 16 / 21 | shoulder_pitch | −100 … +100 | −85 … +175 / −175 … +85 |
| 17 / 22 | shoulder_roll | −45 … +7.7 / −7.7 … +45 | −88 … +3 / −3 … +88 |
| 18 / 23 | shoulder_yaw | −29 … +45 / −45 … +29 | −88 … +84 / −84 … +88 |
| 19 / 24 | elbow | −35 … +34.7 / −34.7 … +35 | −106 … +38 / −38 … +106 |
| 20 / 25 | wrist_roll | −45 … +45 | −180 … +180 |
| 26 | neck_yaw | −30 … +30 | −90 … +90 |
| 27 | neck_pitch | −18.6 … +33.9 | −15 … +39 |

Arm limits sit 5° inside the hand-measured left-arm stops; wrists and neck are the user's chosen ranges. They are
single-joint ranges: some arm poses inside them still touch the body.

Renamed: IDs 20 / 25 are `left_wrist_roll` / `right_wrist_roll` (the robot model's joint name). The old
`left_wrist_yaw` / `right_wrist_yaw` still resolve through `motor_by_hardware_name()` (`hardware_name_aliases()`).

Added: `CAN_BITRATE` (1 Mbit/s), `spinning_rated_torque()` (RS02 6 N·m, RS03 20 N·m), `motor_by_hardware_name()`,
`hardware_name_aliases()`.

<br>

## 3.3.0 — 2026-12-01

**Fixes from the independent review (2026-12-01, `opus@high`, 18 findings), the N100 raw-frame timing, and
clean-up from the performance survey. No value changes. Measured: a 24-motor command + feedback cycle takes 0.63 µs
in C++ with no allocation, so the SDK is not a bottleneck at 50 or 500 Hz.**

Behaviour changes, all toward refusing bad input:
- Safety: `exceeds_joint_limit` / `exceeds_stop_limit` treat a non-finite position as exceeded; a non-finite or
  negative margin is rejected.
- `Motor::set_active_report` sends `01 02 03 04 05 06 F_CMD 00` (RobStride manual, communication type 24); it sent
  F_CMD in byte 0. Not yet confirmed on a motor.
- `Motor` rejects a motor ID outside 1–254 (`MOTOR_ID_MIN`, `MOTOR_ID_MAX`).
- `FeedbackHub::route` returns no motor for a frame `ingest_feedback` rejects; `poll_feedback` keeps waiting past it.
- `SocketCan::recv` skips remote and error frames, keeps one deadline across `EINTR`, and maps an infinite timeout to a
  blocking wait.
- `clip_foot_roll` rejects non-finite inputs, `limit <= 0` and `iterations < 1`.
- `bus_map()` returns a copy (it returned a reference that `reset_bus_map_cache()` could free).
- `robot("ver3")` validates the model once.
- N100: `latest()` and `waitForSample()` return false once the reader stopped; `read_timeout_ms < 1` throws; a throwing
  sample callback is recorded in `lastError()` and no longer stops the reader; `stop()` may be called from the callback;
  `seq` keeps counting across `start()`.

Added:
- N100 `ImuSample.raw_device_timestamp_us`, `raw_host_timestamp_ns`, `raw_frames` (timing of the 0x40 IMU frame), and
  a frame-end check for ground frames.
- `decode_feedback_fault_bits` / `feedback_fault_bit_names` (type-2 feedback bits) and `decode_fault_status_bits` /
  `fault_status_bit_names` (0x3022 `faultSta`). `decode_fault_bits` / `fault_bit_names` are `[[deprecated]]`.

Clean-up: motor model data in one table; CMake reuses an existing `nlohmann_json` target and leaks no cache entries.

Not changed: `SocketCan` sets no `CAN_RAW_FILTER`; `read_parameter_*`, `read_mechanical_position` and `poll_feedback`
read the bus directly and drop other frames, so read parameters before the control loop or pump a `FeedbackHub`.

<br>

## 3.2.1 — 2026-12-01

**Usable without cloning (user, 2026-12-01): a consumer can pull the SDK with CMake `FetchContent`. Build fixes only;
the library and its values are unchanged.**

- As a subproject the SDK builds no tests or examples (`ROBONEX_SDK_BUILD_TESTS` / `ROBONEX_SDK_BUILD_EXAMPLES`, off) and
  leaves `CMAKE_BUILD_TYPE` and the consumer's `BUILD_TESTING` alone; standalone builds keep `BUILD_TESTING` /
  `BUILD_EXAMPLES`.
- nlohmann-json: the installed one when found, otherwise the official v3.11.3 release archive (SHA-256 checked). It is
  a private build dependency, so the installed package config no longer requires it.
- README: "Use without cloning".

<br>

## 3.2.0 — 2026-12-01

**Motor armature (rotor inertia reflected at the output) joins the motor specs (user, 2026-12-01: values that are not
training settings belong in the SDK). Values are the RobStride RS-series specification (2026-10-09; rs02 p11, rs03,
rs00 p3, rs05 p27, rs10p p35) and equal robonex-common 2.8.0 `MOTOR_PHYSICS` armature. Friction values stay out (no
official value).**

- `robonex::robstride::armature(model)`: rs02 0.0042, rs03 0.02, rs05 0.0007, rs00 0.001, rs10p 0.00625 kg·m².
- robonex-description, robonex_rl_lab and robstride-motor-test read it from the SDK instead of their own copies.

<br>

## 3.1.0 — 2026-12-01

**The WHEELTEC N100 IMU driver joins the SDK (user, 2026-12-01): IMU communication now lives next to the RobStride motor
communication. Moved from imu-n100-test `src/cpp_n100` (`28830e7`) with only the namespace (`n100` →
`robonex::sensors::n100`), include paths (`n100/…` → `robonex/sensors/n100/…`) and include guards changed; its
hardware-free protocol test gives the same 62 results. The Python SDK 3.1.0 compiles this driver into
`robonex_sdk_py.sensors.n100`.**

- `robonex/sensors/n100/`: `protocol.hpp` (FDILink frames), `crc.hpp`, `serial_port.hpp`, `math.hpp` (`Vec3`, `Quat`,
  `Euler`, `projectedGravity`), `imu_driver.hpp` (`ImuDriver`, `DriverConfig`, `ImuSample`, `DriverStats`).
- `tests/sensors/test_n100_protocol.cpp`.
- `example/n100/`: the `read_imu` and `rl_observation` examples from imu-n100-test (`-DBUILD_EXAMPLES=ON`); imu-n100-test
  is deleted by the user, its history is bundled in the humanoid library `archive/2026-12-01_imu-n100-test/`.

<br>

## 3.0.0 — 2026-12-01

**First C++ SDK for the Ver.3 robot; its version follows `robonex_sdk_python` 3.0.0 (robonex-common 2.8.0 → 3.0.0).
Laid out after unitree_sdk2 (`include/robonex/...`, `src/`, `cmake/` package config; built from source, no prebuilt
`lib/`). Hardware only: communication, message format, motor specs and the safety rails; training settings stay in
robonex_rl_lab and reach deploy through the policy manifest. Ver.3 only (Ver.2 stays on the 2.x Python tags). Every
value equals `robonex_sdk_python` 3.0.0 bit for bit (`tests/equivalence`, 4350 values).**

- `robonex::can`: `CanBus` interface, `SocketCan`, `drain`.
- `robonex::robstride`: protocol constants and codec, fault bits, motor specs (torque, speed, kp/kd range), `Motor`,
  `FeedbackHub`. No motor model is blocked (user, 2026-12-01); the RS10P kp/kd range is still unverified and the spec
  keeps kp 0–500 / kd 0–5.
- `robonex::robot`: motor table by ID (hardware name, motor model, group, command limits), bus map, `Robot` for Ver.3
  (`robot::ver3`: motor IDs, measured leg stop limits, foot-roll clip by motor ID).
- `robonex::safety`: command and stop limits by motor ID, foot-roll clip. Arm and neck limits (IDs 16–27) are CAD
  or provisional values with no consent gate (user, 2026-12-01: no arm policy is deployed before they are measured).
- `robonex::sensors`: N100 IMU port, baud rate, mount roll and the expected upright gravity.
- Not in the C++ SDK: joint names per model, policy joint order, default and lean25 pose, action normalization / scale /
  clip, joint gains, armature, passive closed-loop joints, hold pose (training settings), the robot identity file and the
  placeholder-limit consent gate.
- Built with `-ffp-contract=off` so no fused multiply-add changes a result against Python.
