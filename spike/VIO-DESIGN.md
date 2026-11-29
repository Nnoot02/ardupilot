# VIO injector and EKF external-nav design (SITL + PyBullet)

Status: spike deliverable. Files:

- `spike/vio_inject.py` - truth UDP -> MAVLink VIO -> optional GCS mission -> CSV
- `spike/vio.parm` - ArduPilot parameters for the rig
- `spike/VIO-DESIGN.md` - this document

Everything below was verified against the ArduPilot tree at
`/home/nnoot/src/ardupilot-pybullet-spike` (master, firmware built at
`build/sitl/bin/arducopter`). Line references are to that tree.

## 1. Verified ArduPilot behaviour

| Question | Answer | Source |
| --- | --- | --- |
| `VISO_TYPE` for MAVLink input | `1` (`0:None, 1:MAVLink, 2:IntelT265, 3:VOXL(ModalAI)`), reboot required | `libraries/AP_VisualOdom/AP_VisualOdom.cpp:34` |
| `VISO_TYPE` is an enable flag | `AP_PARAM_FLAG_ENABLE`: the library is inert at 0 and the EKF pre-arm check rejects ExternalNav sources without it | `AP_VisualOdom.cpp:37`, `AP_NavEKF_Source.cpp:545` |
| ExternalNav value for `EK3_SRC1_*` | `6` for POSXY, VELXY, POSZ, VELZ and YAW | `libraries/AP_NavEKF/AP_NavEKF_Source.cpp:30,37,44,51,58` |
| Must GPS stay enabled? | No, but it is the cheapest way to get an origin and home. With GPS enabled and *not* used as a nav source, the EKF still reads it and sets its own origin from the first good fix | `AP_NavEKF3_Measurements.cpp:692-716` |
| Alternative origin with no GPS | `SET_GPS_GLOBAL_ORIGIN` (MAVLink id 49) -> `GCS_MAVLINK::set_ekf_origin()`, refused if an origin already exists | `libraries/GCS_MAVLink/GCS_Common.cpp:3895-3949` |
| How home appears | Copter's fast task copies home from the EKF as soon as EKF location is valid; `set_home` requires `ahrs.has_origin()` | `ArduCopter/commands.cpp:4-20`, `:58-66` |
| Is EXTNAV position fused without an origin? | Yes - `readyToUseExtNav()` only needs tilt alignment plus data - but `get_location()`/home/takeoff still need the origin | `AP_NavEKF3_Control.cpp:651-662`, `:313` |
| Minimum ext-nav interval | 20 ms => 50 Hz maximum; injected at 25 Hz (40 ms) | `libraries/AP_NavEKF3/AP_NavEKF3.h:512` |
| Yaw accuracy used by the EKF | floored at 5 deg regardless of what the message says (`angErr` -> `MAX(angErr, radians(5))`) | `AP_NavEKF3_Measurements.cpp:1141` |
| Quality of `VISION_POSITION_ESTIMATE` | decoded with `quality = 0` hard-coded, so `VISO_QUAL_MIN` must be 0 or -1 or the message is dropped | `GCS_Common.cpp:4084`, `AP_VisualOdom.cpp:115` |
| Health gate before arming | `AP_VisualOdom` must have received data within 300 ms; arming check "VisualOdom" is bit 18 of `ARMING_SKIPCHK` | `AP_VisualOdom_Backend.cpp:36`, `AP_Arming.cpp:2116`, `AP_Arming.h:46` |

### 1.1 Delay semantics (the part that is easy to get wrong)

`VISION_POSITION_ESTIMATE` timestamps are *not* simply fused as given:

1. `handle_common_vision_position_estimate_data()` converts `usec` to the local
   boot clock (`GCS_Common.cpp:4072`) and calls the visual-odom backend.
2. `AP_VisualOdom_MAV::handle_pose_estimate()` passes `VISO_DELAY_MS` into the
   EKF (`AP_VisualOdom_MAV.cpp:51`).
3. `NavEKF3_core::writeExtNavData()` subtracts it:
   `timeStamp_ms = timeStamp_ms - delay_ms` (`AP_NavEKF3_Measurements.cpp:1124`,
   velocity at `:1164`), then subtracts half a filter step and clamps to the
   fusion horizon (`:1128`).
4. `VISO_DELAY_MS` also raises `maxTimeDelay_ms`, which sizes the IMU buffer and
   the external-nav observation buffers (`AP_NavEKF3_core.cpp:88,98,109`).

Consequences:

- The injector holds each truth sample for `--delay-ms`, then transmits it
  stamped with **its own measurement time plus the same delay**. The EKF then
  fuses it at exactly the sample time.
- `VISO_DELAY_MS` **must equal** `--delay-ms`. If it is left at its default of
  10 ms while `--delay-ms` is 0, the EKF treats every sample as 10 ms older than
  it is; if it is 0 while samples are delayed by 100 ms, the EKF's delay
  buffers are sized for ~10-20 ms and the timestamp is clamped to the fusion
  horizon (`:1128`), so the delay is silently discarded.
- The injector reads the parameter back over MAVLink and prints a
  `VISO_DELAY_MS=.. but --delay-ms=..` failure; `--param-audit strict` aborts.

### 1.2 Frame and sign conventions

The PyBullet backend already publishes ArduPilot conventions
(`spike/robot_spike.py:201` `vector_to_AP(v) = (x, -y, -z)`): position and
velocity in NED metres / m/s relative to the spawn point, attitude as
`(roll, pitch, yaw)` radians in NED. The injector forwards them unchanged; it
applies no rotation and no sign change.

For the MAVLink backend, `rotate_and_correct_position()` applies no rotation and
no offset: `_use_posvel_rotation` is only set by `request_align_yaw_to_ahrs()`
(Intel T265 path) and `_pos_correction` is only changed by
`align_inactive_sources()`, which deliberately skips both axes when the active
POS source is ExternalNav (`AP_NavEKF_Source.cpp:275,297`). `VISO_ORIENT`,
`VISO_POS_X/Y/Z` and `VISO_SCALE` are therefore belt-and-braces here (scale 1,
orientation 0, offsets 0).

## 2. Parameters

`spike/vio.parm` is the authoritative list. Values and reasoning:

| Parameter | Value | Why |
| --- | --- | --- |
| `VISO_TYPE` | 1 | MAVLink backend; reboot required |
| `VISO_DELAY_MS` | 0 | must equal `--delay-ms`; 0..250 allowed |
| `VISO_POS_M_NSE` | 0.1 | minimum (range 0.1..10), floors the covariance we send |
| `VISO_VEL_M_NSE` | 0.05 | minimum (0.05..5) |
| `VISO_YAW_M_NSE` | 0.05 | minimum (0.05..1.0 rad) |
| `VISO_QUAL_MIN` | 0 | pose messages are decoded with quality 0 |
| `VISO_ORIENT` | 0 | Forward; no rotation of injected position |
| `VISO_POS_X/Y/Z` | 0/0/0 | no camera lever arm |
| `VISO_SCALE` | 1 | no scaling |
| `AHRS_EKF_TYPE` | 3 | EKF3 |
| `EK3_ENABLE` | 1 | |
| `EK3_PRIMARY` | 0 | single lane is enough |
| `EK3_SRC1_POSXY` | 6 | ExternalNav |
| `EK3_SRC1_VELXY` | 6 | ExternalNav (needs `VISION_SPEED_ESTIMATE`) |
| `EK3_SRC1_POSZ` | 6 | ExternalNav altitude |
| `EK3_SRC1_VELZ` | 6 | ExternalNav |
| `EK3_SRC1_YAW` | 6 | ExternalNav yaw reset + fusion |
| `EK3_SRC_OPTIONS` | 0 | leave per-core sources and ExtNav/optflow alignment off |
| `GPS1_TYPE` | leave default (1 = AUTO) | GPS supplies origin/home only, see section 1 |

Optional only for a no-GPS run: `GPS1_TYPE 0` plus `ARMING_SKIPCHK 8`
(bit 3 = GPS lock). Do **not** skip bit 18: the VisualOdom arming check is what
proves the injector is streaming before arming.

## 3. Message sequence

### 3.1 Injector -> autopilot, steady state (25 Hz)

Both messages carry the same `usec` and `reset_counter`:

```
VISION_POSITION_ESTIMATE (id 100)
  usec            ap_clock(sample_time) + delay_us
  x, y, z         truth position + N(0, pos_sigma)          [NED, m]
  roll, pitch, yaw truth attitude + N(0, att_sigma)         [rad]
  covariance[21]  diag x/y/z = pos_sigma^2, roll/pitch/yaw = att_sigma^2
  reset_counter   0, incremented after a dropout

VISION_SPEED_ESTIMATE (id 103)
  usec            same as above
  x, y, z         truth velocity + N(0, vel_sigma)          [NED, m/s]
  covariance[9]   diag = vel_sigma^2
  reset_counter   same as above
```

`set_position_target_local_ned` is not used for the stream; it belongs to the
GCS role below.

### 3.2 GCS role

1. **Link up.** Connect `--connect` (default `tcp:127.0.0.1:5760`), send a
   `HEARTBEAT` (GCS, 1 Hz) so ArduPilot registers the link, wait for a
   component-1 heartbeat.
2. **Configure telemetry.** `MAV_CMD_SET_MESSAGE_INTERVAL` (511) at
   LOCAL_POSITION_NED 25 Hz, ATTITUDE 10 Hz, GLOBAL_POSITION_INT 5 Hz,
   EKF_STATUS_REPORT 2 Hz, SYSTEM_TIME / HOME_POSITION / GPS_GLOBAL_ORIGIN 1 Hz.
3. **Parameter audit.** `PARAM_REQUEST_READ` for the table in section 2 plus
   `GPS1_TYPE`, `EK3_SRC_OPTIONS`, `EK3_GLITCH_RAD`; print a table, and with
   `--param-audit strict` abort on any mismatch.
4. **Wait for readiness.** EKF origin seen (`GPS_GLOBAL_ORIGIN`) or sent by us
   (`SET_GPS_GLOBAL_ORIGIN`, default `--send-origin auto` after 20 s without
   one), `HOME_POSITION` received, `LOCAL_POSITION_NED` flowing,
   `VISION_*` streaming, and `EKF_STATUS_REPORT.flags & EKF_POS_HORIZ_ABS`
   (bit 16).
5. **GUIDED.** `SET_MODE` with `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED` and
   `custom_mode = 4` (`ArduCopter/mode.h:83`), repeated at 1 Hz until the
   heartbeat confirms it.
6. **Arm.** `COMMAND_LONG` `MAV_CMD_COMPONENT_ARM_DISARM` (400), param1 = 1,
   repeated at 0.5 Hz until `base_mode & MAV_MODE_FLAG_SAFETY_ARMED`.
7. **Takeoff.** `COMMAND_INT` `MAV_CMD_NAV_TAKEOFF` (22) with
   `frame = MAV_FRAME_GLOBAL_RELATIVE_ALT` and `z = --alt`. Copter's handler
   rejects any other frame (`GCS_MAVLink_Copter.cpp:612-631`); the altitude is
   interpreted above home and converted to above-origin, which is why home must
   exist first (`mode_guided.cpp:160-188`).
8. **Hold.** `SET_POSITION_TARGET_LOCAL_NED` at 4 Hz,
   `frame = MAV_FRAME_LOCAL_NED`, `type_mask = 0x0FF8` (use position, ignore
   velocity/accel/yaw/yaw rate), target `(--hold-n, --hold-e, -|--alt|)`.
9. **Log.** Every `LOCAL_POSITION_NED` is interpolated against the truth buffer
   at the message's `time_boot_ms` and written to CSV.
10. **End.** `--duration` (from takeoff complete) then `--end-action none|land|rtl`.

### 3.3 Clock model

`SYSTEM_TIME.time_boot_ms` gives `ap_boot_us - injector_monotonic_us`; the
maximum observed candidate is used (each observation is biased low by transport
delay). Message timestamps are then built in the autopilot's boot-time domain.
If no `SYSTEM_TIME` arrives, the injector falls back to its own uptime and
ArduPilot's `JitterCorrection` (`libraries/AP_RTC/JitterCorrection.cpp:50`)
absorbs the constant offset. The backend's `timestamp` field (simulation
seconds) is only used for diagnostics and ordering. SITL's
`AP_HAL::micros64()` is `stopped_clock_usec()` (simulation time,
`libraries/AP_HAL_SITL/system.cpp:207`), not `CLOCK_MONOTONIC`. Run the injector
at `speedup=1`; at 10x, wall-clock delays and dropout windows are ~10x longer
in simulated time and every latency result is invalid.

## 4. Dropout test

`--dropout START:DURATION` (repeatable, seconds relative to takeoff complete)
stops the VISION_* stream for the window and resumes it with `reset_counter`
incremented. The reset drives `posReset = true` in `writeExtNavData`, and
`FuseExtNav` then calls `ResetPositionNE()` to the new measurement
(`AP_NavEKF3_PosVelFusion.cpp:638-645`), bypassing the innovation gates that
would otherwise reject a large jump.

Expected behaviour: the EKF dead-reckons on IMU + the last velocity while the
stream is down. Position aiding times out after `posRetryTimeUseVel_ms`
10 s (`AP_NavEKF3.h:490`); `horiz_pos_abs` drops
(`AP_NavEKF3_Control.cpp:829,846`) and Copter's EKF check triggers
`FS_EKF_ACTION` (default Land) about a second later
(`ArduCopter/ekf_check.cpp:30-110`). Keep test dropouts under ~8 s to stay in
GUIDED; longer windows are a legitimate failsafe test but the vehicle will land.

## 5. CSV schema

One row per `LOCAL_POSITION_NED`:

```
t_wall_s, ap_boot_ms, phase, mode, armed, vio_on,
ekf_n, ekf_e, ekf_d, ekf_vn, ekf_ve, ekf_vd,
truth_n, truth_e, truth_d, truth_vn, truth_ve, truth_vd,
err_n, err_e, err_d, err_3d, err_h,
inj_n, inj_e, inj_d, inj_age_ms, ap_sample_age_ms
```

`phase` is the injector's state at row time. `inj_*` is the last sample actually
transmitted (noisy), so injector noise can be separated from EKF error.
`truth_*` is empty when no truth sample brackets the EKF timestamp within
`--max-truth-gap-ms`. `ap_sample_age_ms` is the age of the `LOCAL_POSITION_NED`
message when it was logged (link + scheduling latency).

Note when analysing: the EKF output at time *t* reflects measurements fused at
the fusion horizon, i.e. roughly `VISO_DELAY_MS + filter horizon` behind *t*.
For step-response work either use `--delay-ms 0` or cross-correlate the error
trace against the commanded step before quoting latency.

## 6. Caveats

- **One GCS per TCP port.** `tcp:127.0.0.1:5760` is SITL's serial port and
  accepts one connection. If the parent's MAVProxy already owns 5760, run the
  injector on a different endpoint (`--connect`) or let it be the only GCS.
- **Unique sysid.** Default `--sysid 250 --compid 191`; MAVProxy uses 255.
  Two GCSs sharing a sysid invite routing loops if SITL forwards between links.
- **Injection rate.** 25 Hz is comfortable; above 50 Hz the EKF silently drops
  updates (`extNavIntervalMin_ms = 20`). The injector refuses `--rate > 50`.
- **Yaw noise floor.** The EKF never trusts injected yaw better than 5 deg
  (`AP_NavEKF3_Measurements.cpp:1141`), so `--att-sigma` below ~0.029 rad does
  not tighten the filter. `VISO_YAW_M_NSE` has the same effect via the
  clamp in `AP_VisualOdom_MAV.cpp:43`.
- **Covariance is per-axis.** ArduPilot computes
  `posErr = sqrt(cov[0]+cov[6]+cov[11])` (`GCS_Common.cpp:4079-4082`), i.e. the
  3D 1-sigma magnitude, then clamps to `VISO_POS_M_NSE`. The injector writes
  per-axis variances, so the reported error is `sqrt(3) * sigma`.
- **Altitude is external nav.** With `EK3_SRC1_POSZ=6` the baro is not fused;
  absolute altitude above the EKF origin is the injected `-z`. Home is at the
  spawn point, so `--alt` in the takeoff command and truth `-z` agree.
- **Arming needs a live stream.** `VISO_TYPE=1` + no packets for 300 ms gives
  `VisOdom: not healthy`; always start the injector before arming.
- **GPS origin already set wins.** `set_ekf_origin()` refuses to move an
  existing origin (`GCS_Common.cpp:3908-3911`), so decide the NED origin before
  the first GPS fix if it matters. For this rig the truth origin is the spawn
  point and any SITL home is equivalent, because the EKF initialises its
  position from the first external-nav sample.
- **Speedup.** Keep SITL at 1x. The injector's delay buffer is wall-clock based
  (matching `AP_HAL::micros64()`), while the physics `timestamp` advances with
  `SIM_SPEEDUP`; at other ratios the two drift apart.
- **Link loss.** If the autopilot heartbeat stops for 5 s the injector aborts and
  reports `lost autopilot heartbeat` rather than streaming into the void.

## 7. Usage

```bash
# 1. backend already publishing truth on udp 9010, SITL running with vio.parm
.venv/bin/python spike/vio_inject.py --no-fly --duration 20 --csv spike/out/vio_smoke.csv

# 2. full GCS run: GUIDED, arm, 3 m takeoff, hold 5 m north for 60 s
.venv/bin/python spike/vio_inject.py --alt 3 --hold-n 5 --duration 60

# 3. 60 ms transport delay (VISO_DELAY_MS 60 required) and one 4 s dropout
.venv/bin/python spike/vio_inject.py --delay-ms 60 --dropout 15:4

# 4. strict parameter audit, no flight
.venv/bin/python spike/vio_inject.py --param-audit strict --no-fly --duration 5
```

Exit code is 0 only if no mission failure was recorded.

## 8. Static verification performed

No SITL, MAVProxy or physics backend was started. Checks run:

```
$ python3 -m py_compile spike/vio_inject.py          # OK (system CPython)
$ .venv/bin/python -m py_compile spike/vio_inject.py # OK (CPython 3.12, repo venv)
```

An API smoke test under `.venv/bin/python` (pymavlink 2.4.50) also passed:

- module import, argparse defaults, `--dropout START:DURATION` parsing;
- truth interpolation and the `ClockMapper` round trip;
- real MAVLink encoding (via `MAVLink(BytesIO(...))`) of `HEARTBEAT`,
  `VISION_POSITION_ESTIMATE`, `VISION_SPEED_ESTIMATE`,
  `SET_POSITION_TARGET_LOCAL_NED`, `COMMAND_INT` takeoff,
  `COMMAND_LONG` arm / set-message-interval, `SET_MODE`,
  `PARAM_REQUEST_READ` and `SET_GPS_GLOBAL_ORIGIN` - 9 messages, 487 bytes;
- `VioInjector` with the 60 ms delay buffer: newest due sample wins, the
  dropout window transmits nothing, `reset_counter` increments on resume, and
  the pose/velocity covariances are 21 and 9 elements;
- a full `Mission.step()` walkthrough covering `WAIT_HB -> WAIT_READY ->
  SET_MODE -> ARM -> TAKEOFF -> HOLD -> END -> DONE`, the `--no-fly` path and
  a `0.2:0.3` dropout window.

Editor-side syntax diagnostics were clean on every write.

Every pymavlink call and field name used was checked against the installed
dialect source (`.venv/lib/python3.12/site-packages/pymavlink/dialects/v20/
ardupilotmega.py`): `VISION_POSITION_ESTIMATE` fields `(usec, x, y, z, roll,
pitch, yaw, covariance[21], reset_counter)` and `VISION_SPEED_ESTIMATE` fields
`(usec, x, y, z, covariance[9], reset_counter)`.

`build/sitl/bin/arducopter` contains `AP_VisualOdom_MAV`, `AP_NavEKF3`, the
`VISO` parameter group and the `EK3_SRC` checks, so the firmware under test
really does include both paths.

## Flow + range fallback (added during bring-up)

`vio.parm` only defines source set 1 (VIO). `vio_flow.parm` adds source set 2 as
optical flow + SITL rangefinder:

    FLOW_TYPE        10     # SITL optical flow backend
    SIM_FLOW_ENABLE  1
    SIM_FLOW_RATE    50
    RNGFND1_TYPE     1      # SITL rangefinder
    EK3_SRC1_VELXY   5      # flow velocity; VIO position stays the slow path
    EK3_SRC2_POSXY   0
    EK3_SRC2_VELXY   5      # OpticalFlow
    EK3_SRC2_POSZ    2      # RangeFinder
    EK3_SRC2_YAW     1      # Compass

`vio_inject.py --fallback-source-set 2 --primary-source-set 1` switches sets
with `MAV_CMD_SET_EKF_SOURCE_SET` (MAVLink values are 1=primary, 2=secondary,
3=tertiary). It switches to 2 when a dropout window starts and back to 1 when
VIO resumes; 0 disables switching.

Run the VIO rig at `speedup=1`. At 10x, a nominal 2 s dropout is ~20 s of
simulated time and the delay numbers become clock artifacts; the earlier
20/40 ms boundary and 2 s failsafe claims were withdrawn for that reason.

At 1x (0.981 kg) 0 ms and 20 ms both hold at 0.018 m RMS horizontal, 0.075 m
max 3D, and a 2 s dropout holds at 0.023/0.114 m. A no-flow 2 s dropout also
holds. Flow+range becomes decisive for long outages: at 1.27 kg / 40 ms, a
15 s dropout with flow holds at 0.070 m RMS / 0.161 m max, while the same 15 s
outage without flow lands (0.778 m RMS / 2.505 m max). A 5 s dropout at 40 ms
holds at 0.026/0.128 m. 40 ms is comfortable at 1x. The 60 ms no-dropout case
aborted SITL at arm repeatedly, so no performance claim is made there.

