### Blocker

1. **VIO/flow experiments ran at `speedup=10` despite `1x` requirement**
   - **Location:** `spike/scenario_runner.py:693`, `spike/VIO-DESIGN.md:168-170,239-241`, `spike/out/SPIKE-REPORT.md:274-356`, `ardupilot-json-pybullet.md:160-185`
   - **Problem:** `fly_vio()` calls `sweep.start_sitl()`, which defaults to `speedup=10`. `vio_inject.py` uses wall-clock `mono_us()` for its delay buffer, 25 Hz send rate, duration, and dropout windows, while SITL's `AP_HAL::micros64()` in lockstep returns `stopped_clock_usec()` (sim time, `libraries/AP_HAL_SITL/system.cpp:207-213`), not `CLOCK_MONOTONIC` as `VIO-DESIGN.md:168-170` claims. At 10x speedup, `--delay-ms D` delays physical truth by `~10*D` ms of sim time while `VISO_DELAY_MS=D`, 25 Hz wall-clock becomes ~2.5 Hz sim-time (triggering `Arm: VisOdom: not healthy` in `spike/out/gps_stress/vio_1270_60ms_flow/vio.log:38`), a 2 s / 5 s dropout becomes ~20 s / ~50 s sim-time (exceeding `posRetryTimeUseVel_ms = 10 s` and causing `ekf_failsafe` to fire), and `vio_20ms/vio.csv` only matches truth on `445/3621` rows. All VIO delay/ceiling (20/40/50/60 ms) and dropout (2 s / 5 s) numbers are therefore artifacts of 10x clock mismatch.
   - **Smallest fix:** Pass `speedup=1` in `scenario_runner.py:693` (and when running standalone `vio_inject.py`), correct `VIO-DESIGN.md:168-170`, and regenerate the VIO/flow/ekf_failsafe suites at `1x`.

2. **`test_guided_timeout` reads stale buffered telemetry and passes even if `GUID_TIMEOUT` fails**
   - **Location:** `spike/firmware_regression.py:149-167`
   - **Problem:** After `arm_and_takeoff()`, `test_guided_timeout()` sends velocity commands for 1.2 s and sleeps 2.5 s without draining `m`. It then reads a single `LOCAL_POSITION_NED` (`line 162`) and `HEARTBEAT` (`line 164`), which returns the oldest buffered messages from right after takeoff (hovering at `~0.025 m/s`) rather than post-timeout state.
   - **Smallest fix:** Drain `m` (`while m.recv_match(blocking=False): pass`) after `time.sleep(2.5)` before reading `LOCAL_POSITION_NED` and `HEARTBEAT`.

---

### High

3. **SYSTEMID cross-check compares a nonlinear F450 chirp against a linear-plant step**
   - **Location:** `spike/systemid_compare.py:130`, `spike/out/systemid_g009/compare.json:3-8`, `spike/out/SPIKE-REPORT.md:435-441`, `ardupilot-json-pybullet.md:217-220`
   - **Problem:** `systemid_test.py:38` runs on `--plant f450` (`pwm ~1415` in `spike/out/systemid_g009/backend.log`), where `P=0.09` has `45.9%` step overshoot (`SPIKE-REPORT.md:256`). `systemid_compare.py:130` defaults `--step` to `spike/out/sweep/rate_f450/gain0.09/rate_step.csv`, which is the **linear** plant (`overshoot_pct=19.648%`, `rise_s=0.03 s`), so the `11.7 Hz` step bandwidth and `0.58` ratio compare two different plants. `systemid_test.py:105,125` also runs at `speedup=10` with wall-clock duration and `rc_override`.
   - **Smallest fix:** Point `--step` to the nonlinear F450 `P=0.09` `rate_step.csv`, run `systemid_test.py` at `speedup=1`, and regenerate `compare.json`.

4. **Companion latency test runs at `speedup=10` with a wall-clock 50 Hz loop and head-of-line blocking proxy**
   - **Location:** `spike/latency_test.py:72,106,127`, `spike/latency_proxy.py:78-79`, `spike/out/SPIKE-REPORT.md:408-426`, `ardupilot-json-pybullet.md:201-209`
   - **Problem:** `latency_test.py` runs SITL at `speedup=10` while stepping its PD loop in wall-clock time (`time.sleep(0.02)` = ~5 Hz sim-time). `DelayedProxy._pump()` calls `time.sleep(self.delay_s)` synchronously per `recv(4096)` chunk, causing head-of-line blocking (capping throughput at `1/delay_s` chunks/s) and ~10x larger sim-time delay (`50 ms` wall-clock ≈ `500 ms` sim-time).
   - **Smallest fix:** Run `latency_test.py` at `speedup=1` and replace `time.sleep()` in `_pump()` with a timestamped FIFO queue.

5. **Position-step rise and settling times are wall-clock seconds at `speedup=10`, not vehicle sim seconds**
   - **Location:** `spike/flight_test.py:160`, `spike/out/SPIKE-REPORT.md:80-95,107-111,184-191`, `ardupilot-json-pybullet.md:101-110,141-143`
   - **Problem:** `flight_test.collect()` records `"t": now - t0` using `time.monotonic()` while SITL runs at `speedup=10`. Reported metrics (e.g., `0.128 s` rise, `0.203 s` settling) are wall-clock times, ~10x shorter than actual simulated flight times (unlike `rate_test.py:71`, which uses `msg.time_boot_ms`).
   - **Smallest fix:** Compute `t` in `flight_test.collect()` from `(msg.time_boot_ms - first_boot_ms) / 1000.0` (or label existing tables as wall-clock at 10x).

---

### Medium

6. **`latency_test.py` defaults do not reproduce `latency_final`**
   - **Location:** `spike/latency_test.py:199-200`, `spike/out/SPIKE-REPORT.md:410`, `ardupilot-json-pybullet.md:204-205`
   - **Problem:** The docs state `Kp 0.2, Kd 1.0` (verified in `spike/out/latency_final/delay_0ms/step.csv:97`), but `latency_test.py` defaults to `--kp 2.0 --kd 1.2`.
   - **Smallest fix:** Change defaults in `latency_test.py:199-200` to `0.2` and `1.0`.

7. **Stale `fw_reg_final/summary.json` (`"passed": 128`)**
   - **Location:** `spike/out/fw_reg_final/summary.json:4`, `spike/firmware_regression.py:142`
   - **Problem:** `summary.json` has `"passed": 128` (`MAV_MODE_FLAG_SAFETY_ARMED`) from before `bool(m.motors_armed())` was added to `firmware_regression.py:142`.
   - **Smallest fix:** Re-run `firmware_regression.py` to refresh `summary.json`.

8. **Contradiction on GPS-denied capability in pitfalls**
   - **Location:** `spike/out/SPIKE-REPORT.md:471-472` vs `266-360`; `ardupilot-json-pybullet.md:94-95` vs `159-187`
   - **Problem:** Both documents state in Pitfalls that the JSON interface does not support GPS-denied estimation ("Keep Gazebo/VIO for that lane"), contradicting their own GPS-denied VIO/EKF sections.
   - **Smallest fix:** Update both pitfall bullets to note that GPS-denied estimation requires `vio_inject.py` + `vio.parm`/`vio_flow.parm` (and `speedup=1`).

9. **`vio_inject.py --param-audit strict` fails on `vio_flow.parm`**
   - **Location:** `spike/vio_inject.py:650`, `spike/VIO-DESIGN.md:135-137`
   - **Problem:** `_audit_params()` hardcodes `EK3_SRC1_VELXY: 6`, whereas `vio_flow.parm` sets `EK3_SRC1_VELXY 5`.
   - **Smallest fix:** Allow `EK3_SRC1_VELXY` in `{5, 6}` (or `5` when `--fallback-source-set > 0`).

---

### Low

10. **Stale numbers, dropped sign, and dead code**
    - `spike/out/SPIKE-REPORT.md:355`: says `5.0 cm` RMS horiz for 2 s flow-fallback dropout; `SPIKE-REPORT.md:296`, `VIO-DESIGN.md:319`, `ardupilot-json-pybullet.md:175`, and `gps_suite_final/summary.csv:4` report `0.064 m` (6.4 cm).
    - `spike/out/SPIKE-REPORT.md:258`: cites linear-plant `0.18` overshoot as `61.4%` vs `65.3%` at `line 149`.
    - `spike/out/SPIKE-REPORT.md:396`: reports `0.024 m/s` for `guided_timeout` vs `0.025 m/s` in `fw_reg_final/summary.json:10`.
    - `spike/out/SPIKE-REPORT.md:436` & `ardupilot-json-pybullet.md:218`: report `phase lag 24.7 deg` at 1 Hz, dropping the minus sign from `systemid_g009/compare.json:15` (`-24.65`).
    - `spike/systemid_compare.py:5-6,24-34`: docstring claims a Hilbert transform and defines unused `analytic()`; `chirp_response()` uses windowed least squares.

---

### Sound

- `firmware_regression.py` (`arming`, `rc_failsafe`, `battery_failsafe`, `mode_transitions`) isolates each test in a fresh SITL instance and verifies expected `STATUSTEXT` and mode transitions (`spike/out/fw_reg_final.log`).
- `plant_model.py` (`--plant f450`), mass/inertia override (`--mass-kg --ixx --iyy --izz`), `PSC_NE_*` naming, `SET_ATTITUDE_TARGET` type-mask findings, `rate_test.py` sim-time `time_boot_ms` logging, and `aggregate_sweep.py` instability filtering (`max |roll| > 60 deg`) are sound and consistent with the artifacts.
