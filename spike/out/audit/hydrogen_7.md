### Findings

#### 1. High — `spike/systemid_compare.py:47-92`, `spike/out/systemid_g009/compare.json:103-106`, `ArduCopter/mode_systemid.cpp:292-294,354,414`
- **Problem**: The `6.8 Hz` (`SYSTEMID`) vs `11.7 Hz` (`rate_step`) comparison is invalid because the two tests measure different closed-loop transfer functions.
- **Evidence**:
  - For `SID_AXIS = 7` (`AxisType::RATE_ROLL`), `ModeSystemId::run()` still runs the outer attitude controller (`attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(target_roll_rad, ...)` with `target_roll_rad = 0` at `ArduCopter/mode_systemid.cpp:354`) and adds `waveform_sample` on top (`libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.cpp:469`). `SIDD.Targ` logs only `waveform_sample` (`ArduCopter/mode_systemid.cpp:414`), not the total rate target `_rate_target_rads.x`.
  - Consequently, `SIDD.Gx / SIDD.Targ` measures $\frac{s G_{\text{rate}}}{s + C_{\text{ang}} G_{\text{rate}}}$ (the outer `ATC_ANG_RLL_P` loop fights the roll excursion), producing the `1.0 Hz` attenuation (`gain: 0.7601`, raw `sidd.csv` RMS ratio `0.898`), `-24.65 deg` phase lead at `1.0 Hz`, and `2.181` resonant peak at `4.5 Hz` in [compare.json](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/systemid_g009/compare.json#L11-L51).
  - By contrast, `rate_step.csv` was flown in `GUIDED` `RATE_ONLY` mode ([rate_test.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/rate_test.py#L49-L53)), where the outer angle loop is inactive.
- **Smallest fix**: Extract `RATE.RDes` (total rate target including the outer angle loop's output) and `RATE.R` from the `.BIN` log to identify the inner rate loop, rather than using `SIDD.Targ` (`waveform_sample`).

#### 2. High — `spike/systemid_compare.py:112-120`, `spike/out/systemid_g009/compare.json:5-7`
- **Problem**: `step_metrics()` estimates `bandwidth_hz_est = 0.35 / rise`, which is a first-order (0% overshoot) formula, on an underdamped step (`19.648%` overshoot) whose `rise_s = 0.03` is quantized to discrete `10 ms` samples without interpolation.
- **Evidence**: `rate_step.csv` is sampled at `100 Hz` (`dt = 0.01 s`); `t10` and `t90` in [systemid_compare.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_compare.py#L112-L120) pick raw sample timestamps, so a 1-sample (`0.01 s`) quantization shift swings `0.35 / rise` from `8.75 Hz` to `17.5 Hz`, and `0.35 / t_r` does not equal $f_{-3\text{dB}}$ for an underdamped second-order response.
- **Smallest fix**: Linearly interpolate `t10` and `t90` between adjacent samples, and compute bandwidth from an underdamped second-order model ($\zeta$ from overshoot, $\omega_n$ from rise time) rather than `0.35 / rise`.

#### 3. Medium — `spike/systemid_test.py:125-134`
- **Problem**: The throttle-override loop drains at most one MAVLink message per `0.05 s` wall-clock sleep while SITL runs at `--speedup=10` (observed `4.74x`–`4.84x` in `backend.log`), causing `LOCAL_POSITION_NED` to queue up and go stale, and updating `rc_override` at only ~`2–4 Hz` sim-time. `args.duration` (`25.0`) is also wall-clock seconds (~`120–250 s` sim-time) vs the `23 s` sim-time chirp.
- **Evidence**: `flight_test.request_streams(m)` ([flight_test.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/flight_test.py#L35)) requests `LOCAL_POSITION_NED` at `20 Hz` sim-time (~`100–200 Hz` wall-clock), while [systemid_test.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_test.py#L125-L134) calls `m.recv_match(..., blocking=False)` once per `time.sleep(0.05)` (`20 Hz` wall-clock).
- **Smallest fix**: Drain all queued `LOCAL_POSITION_NED`/`STATUSTEXT` messages in an inner non-blocking loop each tick (keeping the latest `LOCAL_POSITION_NED`), reduce `time.sleep` to `0.005`, and bound the loop by sim-time (`time_boot_ms`) instead of wall-clock `time.monotonic()`.

#### 4. Medium — `spike/systemid_compare.py:5-6,24-34,53-77`
- **Problem**: Docstring claims Hilbert-transform estimation and defines `analytic(x)` ([systemid_compare.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_compare.py#L24-L34)), which is dead code never called. `chirp_response()` instead fits a constant-frequency sine over fixed `1.0 s` windows, which smears an exponential chirp (`~0.23 * f` Hz/s, ~`3.5 Hz` sweep across `1 s` at `15 Hz`) and includes the `[0.5, 1.5 s]` window straddling `SYSTEM_ID_DELAY = 1.0 s` (`target == 0` for the first half).
- **Evidence**: [systemid_compare.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_compare.py#L5-L77), `libraries/AP_Math/chirp.cpp:81`, and `spike/out/systemid_g009/sidd.csv` (`target == 0.0` until `t = 1.0125 s`, and `t = 16.0..23.63 s` all zero).
- **Smallest fix**: Trim `sidd.csv` to the active chirp (`abs(target) > 0`), remove dead `analytic()` (or update the docstring), and use frequency-scaled windows (fixed cycle count, e.g., `max(0.25, 3.0 / f0)` s) or a cross-spectral estimate.

#### 5. Low — `spike/systemid_test.py:85,93,121,124`
- **Problem**: `--axis` only changes the log string at line 124 without setting `SID_AXIS` via `PARAM_SET`; `target_z = -args.alt` at line 121 is unused; `rows[0]` at line 85 raises `IndexError` if no `SIDD` rows are logged.
- **Smallest fix**: Add `if not rows: raise RuntimeError("no SIDD rows in log")`, remove `target_z`, and either send `PARAM_SET` for `SID_AXIS` or drop `--axis`.

---

### Sound Claims
- **Axis/mode legality** ([systemid.parm](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid.parm#L2-L8), [systemid_test.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_test.py#L111-L123)): Sound. `SID_AXIS 7` (`RATE_ROLL`) requires a manual-throttle mode (`ArduCopter/mode_systemid.cpp:101`) and `time_record (15) > time_const_freq (2.0)` (`line 235`); the script takes off in `GUIDED`, sends `rc_override(m, 1450)`, switches to `STABILIZE`, and then enters `SYSTEMID`.
- **SIDD/SIDS parsing** ([systemid_test.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_test.py#L57-L88), [systemid_compare.py](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_compare.py#L37-L44)): Sound (apart from the empty-`rows` guard); field names and units match `ArduCopter/Log.cpp:513,528`.
