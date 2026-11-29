### Verdict

**Do not accept the reported numbers as delivered.** All four headline claims in [AUDIT-BRIEF.md](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/AUDIT-BRIEF.md) and [SPIKE-REPORT.md](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md) rest on invalid measurements:

1. **VIO delay/dropout (20/40/50/60 ms; 2 s / 5 s) and `ekf_failsafe`** ran at `--speedup=10` while `vio_inject.py` used wall-clock time against SITL's sim-time `stopped_clock_usec()`. Every delay, rate, and dropout duration was distorted by ~10×.
2. **Companion latency (`latency_final`)** ran at `--speedup=10` (~5 Hz sim loop, ~10× sim delay) through a head-of-line-blocking proxy, uses an invalid delay-free 2nd-order `pm_deg_est` formula, truncated the 50 ms transient mid-rise, and has no repeat runs to support the `1–10 ms` spread claim.
3. **SYSTEMID cross-check (`systemid_g009`)** compares two different transfer functions (`SIDD.Gx / SIDD.Targ` includes outer `ATC_ANG_RLL_P` feedback; `rate_step` is inner rate loop only) **and** two different plants (nonlinear F450 chirp vs. linear-plant step).
4. **Firmware regression (`fw_reg_final`)** passed `guided_timeout` by reading stale post-takeoff telemetry and passed `ekf_failsafe` only because 10× speedup stretched a 2 s dropout to ~20 s sim-time.

> **Important repo-state finding:** Between `22:55` and `22:57` (after the four Hydrogen audits at `22:52–22:54`), scripts were partially patched in place (`scenario_runner.py`, `flight_test.py`, `vio_inject.py`, `firmware_regression.py`, `latency_proxy.py`, `latency_test.py`, `systemid_test.py`, `systemid_compare.py`, `scenarios/ekf_failsafe.json`). **None of the published artifacts or docs have been regenerated**, several core defects remain open in the patched code (SYSTEMID transfer function, `pm_deg_est`, single-run spread, fixed 1 s chirp window), and the patches introduced two new bugs (a 0–100% vs. 10–90% rise-time formula mismatch in `systemid_compare.py:121`, and `ekf_failsafe.json` still using `dropout_s: 2` after switching to `speedup=1`).

---

### Consolidated Findings (Ranked by Severity)

#### 1. **Blocker** — VIO/flow delay, ceiling, and dropout numbers are 10× clock-mismatch artifacts *(Code patched; artifacts, docs, and `ekf_failsafe` suite still broken)*
- **Location:** [spike/scenario_runner.py:693-695](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/scenario_runner.py#L693-L695), [spike/scenarios/ekf_failsafe.json:17-28](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/scenarios/ekf_failsafe.json#L17-L28), [libraries/AP_HAL_SITL/system.cpp:207-213](file:///home/nnoot/src/ardupilot-pybullet-spike/libraries/AP_HAL_SITL/system.cpp#L207-L213), [spike/VIO-DESIGN.md:167-170](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/VIO-DESIGN.md#L167-L170), [spike/out/SPIKE-REPORT.md:274-356](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md#L274-L356)
- **Problem:** All committed VIO/flow/EKF-failsafe runs executed SITL at `--speedup=10` while `vio_inject.py` timed its delay buffer, 25 Hz stream, duration, and dropouts in wall-clock time. Contrary to `VIO-DESIGN.md:168-170`, `AP_HAL::micros64()` in lockstep SITL returns `stopped_clock_usec()` (sim time), not `CLOCK_MONOTONIC`. At 10× speedup, `--delay-ms D` delayed physical truth by ~`10*D` ms sim-time while `VISO_DELAY_MS=D`, 25 Hz wall-clock became ~2.5 Hz sim-time, and 2 s / 5 s dropouts became ~20 s / ~50 s sim-time. **Secondary defect introduced by the `22:55` patch:** `scenario_runner.py:694` now passes `speedup=1`, but `scenarios/ekf_failsafe.json:21` still has `"dropout_s": 2`, which is far below EKF3's `posRetryTimeUseVel_ms = 10 s` timeout (`VIO-DESIGN.md:182-187`) and will no longer trigger EKF failsafe Land at 1×.
- **Evidence:**
  - `sitl.log` in `gps_suite_final`, `gps_envelope_final`, `gps_stress`, `gps_cliff`, and `fw_reg_final/ekf_failsafe/...` all show `arducopter ... --speedup 10`.
  - [spike/out/gps_suite_final/vio_20ms/vio.csv](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/gps_suite_final/vio_20ms/vio.csv) matches truth on only `445/3621` rows.
  - [spike/out/gps_stress/vio_1270_60ms_flow/vio.log:38](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/gps_stress/vio_1270_60ms_flow/vio.log#L38) logs `Arm: VisOdom: not healthy` (2.5 Hz sim-time trips the 300 ms freshness check).
  - [spike/out/fw_reg_final/ekf_failsafe/ekf_failsafe/ekf_failsafe_dropout/vio.log:44-54](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/fw_reg_final/ekf_failsafe/ekf_failsafe/ekf_failsafe_dropout/vio.log#L44-L54) triggered `EKF Failsafe: changed to Land Mode` inside a nominal 2 s window only because 10× stretched it to ~20 s sim-time.
- **Smallest fix:** Keep `speedup=1` in `scenario_runner.py:694`, increase `ekf_failsafe.json` to `dropout_s >= 12` and `duration >= 25`, correct `VIO-DESIGN.md:168-170`, and regenerate all VIO/flow/EKF-failsafe artifacts and report tables at 1×.

---

#### 2. **Blocker** — SYSTEMID cross-check measures the wrong transfer function and compares mismatched plants *(Transfer-function bug OPEN in code; artifacts still stale)*
- **Location:** [spike/systemid_compare.py:24-83](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_compare.py#L24-L83), [ArduCopter/mode_systemid.cpp:292-294](file:///home/nnoot/src/ardupilot-pybullet-spike/ArduCopter/mode_systemid.cpp#L292-L294), [ArduCopter/mode_systemid.cpp:354](file:///home/nnoot/src/ardupilot-pybullet-spike/ArduCopter/mode_systemid.cpp#L354), [ArduCopter/mode_systemid.cpp:414-419](file:///home/nnoot/src/ardupilot-pybullet-spike/ArduCopter/mode_systemid.cpp#L414-L419), [libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.cpp:469-471](file:///home/nnoot/src/ardupilot-pybullet-spike/libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.cpp#L469-L471), [spike/out/systemid_g009/compare.json:3-51](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/systemid_g009/compare.json#L3-L51)
- **Problem:**
  1. **Transfer-function mismatch (still open in code):** For `SID_AXIS=7` (`RATE_ROLL`), `ModeSystemId::run()` still runs the outer attitude controller (`target_roll_rad = 0` at `mode_systemid.cpp:354`) and adds `waveform_sample` on top (`AC_AttitudeControl_Multi.cpp:469`). `SIDD.Targ` logs only `waveform_sample`, not the total rate target `_rate_target_rads.x`. Thus `SIDD.Gx / SIDD.Targ` measures $\frac{s G_{\text{rate}}}{s + C_{\text{ang}} G_{\text{rate}}}$ (outer `ATC_ANG_RLL_P` fights roll excursion), whereas `rate_test.py` uses `GUIDED` `RATE_ONLY` (inner rate loop only).
  2. **Plant mismatch & 10× artifact (code default patched, artifact stale):** `systemid_g009` ran on nonlinear `--plant f450` at `--speedup=10`, but `compare.json` compared it against `rate_f450/gain0.09/rate_step.csv` (the **linear** plant, 18.6%/19.6% overshoot vs. 45.9% on nonlinear `rate_f450_nl`).
- **Evidence:**
  - `compare.json:13-50` shows 1.0 Hz attenuation (`gain: 0.7601`), **phase lead** (`phase_lag_deg: -24.65` — misreported in `SPIKE-REPORT.md:436` as `phase lag 24.7 deg`), and a `2.181` peak at 4.5 Hz — the exact signature of outer attitude-loop high-pass coupling.
  - [spike/out/systemid_g009/sitl.log](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/systemid_g009/sitl.log) shows `--speedup 10`; [spike/out/sweep/rate_f450/gain0.09/summary.json](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/sweep/rate_f450/gain0.09/summary.json) has `overshoot_pct: 18.58%`, whereas [spike/out/sweep/rate_f450_nl/gain0.09/summary.json](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/sweep/rate_f450_nl/gain0.09/summary.json) has `overshoot_pct: 45.90%`.
- **Smallest fix:** Dump `RATE.RDes` (total rate target including outer loop output, logged at `mode_systemid.cpp:419`) and `RATE.R` from the `.BIN` log in `systemid_test.py`, identify `RATE.R / RATE.RDes` in `systemid_compare.py`, compare against `rate_f450_nl/gain0.09/rate_step.csv`, and regenerate `systemid_g009/compare.json` at `speedup=1`.

---

#### 3. **High** — Companion latency results (`latency_final`) are invalid (10× timebase, HoL-blocking proxy, truncated 50 ms run) and `pm_deg_est` / `1–10 ms` claims remain unsupported *(Proxy/speedup patched in code; `pm_deg_est`, single-trial design, and artifacts still broken)*
- **Location:** [spike/latency_test.py:153-200](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/latency_test.py#L153-L200), [spike/out/latency_final/summary.json:1-56](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/latency_final/summary.json#L1-L56), [spike/out/SPIKE-REPORT.md:408-426](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md#L408-L426)
- **Problem:**
  1. **Stale 10× + HoL-blocking artifacts:** `latency_final` ran at `--speedup=10` (making nominal `1–50 ms` delays ~`10–500 ms` sim-time and the 50 Hz loop ~5 Hz sim-time) through the old synchronous `recv -> sleep -> sendall` proxy that coalesced/rate-limited telemetry to `1/delay_s`. (`latency_proxy.py` and `latency_test.py` were patched at `22:56` to use `speedup=1`, `queue.Queue`, `TCP_NODELAY`, `--kp 0.2 --kd 1.0`, and `--duration 14.0`, but `latency_final/` was not regenerated.)
  2. **Invalid `pm_deg_est` formula (still open in code):** `analyze()` (`latency_test.py:185-191`) maps percent overshoot to phase margin using the delay-free, linear 2nd-order formula, which does not apply to a loop with pure transport delay $e^{-sT}$ and velocity saturation.
  3. **Unsupported `1–10 ms` spread claim & unsettled/truncated runs (still open in code):** `latency_test.py` runs only one trial per delay (no `--repeats` / variance baseline for `SPIKE-REPORT.md:423-424`), and in `latency_final`, `delay_50ms` was still climbing at the end of the 9 s window while all delays had `settle_s ≈ 6.98–7.00 s` (never settled within ±2%).
- **Evidence:**
  - [spike/out/latency_final/delay_0ms/sitl.log:7-8](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/latency_final/delay_0ms/sitl.log#L7-L8): `--speedup 10`.
  - [spike/out/latency_final/delay_50ms/step.csv:2-9](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/latency_final/delay_50ms/step.csv#L2-L9): `pos_n` frozen across 2–3 consecutive 20 ms ticks (`-0.0039` ×3, `-0.004` ×5); last row (`t=8.98 s`): `pos_n=1.403 m`, `vel_n=+0.101 m/s` (still climbing).
  - [spike/out/latency_final/delay_0ms/step.csv:2,95-96](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/latency_final/delay_0ms/step.csv#L2): pre-step drift from `-0.003 m` to `+0.074 m` shifted `baseline` away from `target_n`.
- **Smallest fix:** Remove `pm_deg_est` (report overshoot, rise, settling, and peak error directly, or measure open-loop frequency response), add `--repeats` (e.g. `n >= 3`) to quantify run-to-run spread, and regenerate `latency_final/` at `speedup=1`.

---

#### 4. **High** — `systemid_compare.py` step-bandwidth estimator now uses the 0–100% rise-time formula with 10–90% rise time *(NEW bug in `22:57` patch; plus stale `compare.json`)*
- **Location:** [spike/systemid_compare.py:101-125](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_compare.py#L101-L125), [spike/out/systemid_g009/compare.json:5-7](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/systemid_g009/compare.json#L5-L7)
- **Problem:** The original `compare.json` used `0.35 / rise` (a 1st-order 0%-overshoot rule) on uninterpolated `10 ms` samples (`rise_s = 0.03 s` → `11.7 Hz`). The `22:57` patch added linear interpolation for `t10`/`t90` and switched to a 2nd-order formula, **but** line 121 computes `wn = (math.pi - math.acos(zeta)) / (rise * math.sqrt(1 - zeta ** 2))`. That expression is the **0–100% rise time** $t_{r,0\to 100}$, not the **10–90% rise time** $t_{r,10\to 90}$. Feeding `t90 - t10` into it systematically overestimates $\omega_n$ and bandwidth by ~25–35%.
- **Evidence:** `systemid_compare.py:101-113` defines `rise = t90 - t10` (`lo = 0.1 * target`, `hi = 0.9 * target`), while line 121 applies $\omega_n = \frac{\pi - \arccos(\zeta)}{t_r \sqrt{1-\zeta^2}}$ (which solves $y(t_r) = 1$ from $y(0) = 0$).
- **Smallest fix:** Either measure `t100` (first crossing of `target`) for the analytical formula, or solve the exact 2nd-order step equation $1 - \frac{e^{-\zeta \omega_n t}}{\sqrt{1-\zeta^2}}\sin(\omega_d t + \arccos\zeta) \in \{0.1, 0.9\}$ numerically for $\omega_n t_{10\to 90}(\zeta)$.

---

#### 5. **High** — `fw_reg_final` passed `guided_timeout` via stale buffered telemetry and `arming` without reason check *(Code patched; `fw_reg_final` artifacts and report still stale)*
- **Location:** [spike/out/fw_reg_final/summary.json:4,10](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/fw_reg_final/summary.json#L4), [spike/out/SPIKE-REPORT.md:396](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md#L396), [spike/firmware_regression.py:134-187](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/firmware_regression.py#L134-L187)
- **Problem:** In the committed `fw_reg_final` run, `test_guided_timeout` never drained queued MAVLink packets after takeoff/sleep and never checked that the vehicle actually accelerated during the velocity command, so `|v|=0.025 m/s` was stale post-takeoff hover data. `test_arming` also ignored `STATUSTEXT` reason and wrote raw bitmask `"passed": 128` to `summary.json:4`. (`firmware_regression.py` was patched at `22:56` to fix all of these plus `speedup=1`, `--only` validation, and the doubled `ekf_failsafe/ekf_failsafe/` directory, and `fw_reg_1x` had just started at `22:57`, but `fw_reg_final` and `SPIKE-REPORT.md` are still from the broken run.)
- **Evidence:** [spike/out/fw_reg_final/summary.json:4,10](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/fw_reg_final/summary.json#L4) has `"passed": 128` and `|v|=0.025 m/s` (no `peak=` field); [spike/out/fw_reg_final/arming/sitl.log:7](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/fw_reg_final/arming/sitl.log#L7) ran at `--speedup 10`; [spike/out/fw_reg_final2.log](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/fw_reg_final2.log) is an incomplete run.
- **Smallest fix:** After fixing `ekf_failsafe.json` for 1× (Finding 1), re-run `firmware_regression.py` to replace `fw_reg_final/`, delete `fw_reg_final2/`, and update `SPIKE-REPORT.md:396`.

---

#### 6. **High** — Position-step rise and settling times in `SPIKE-REPORT.md` are 10×-compressed wall-clock seconds *(Code patched; artifacts and report still stale)*
- **Location:** [spike/flight_test.py:159-161](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/flight_test.py#L159-L161), [spike/out/run2/summary.txt](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/run2/summary.txt), [spike/out/SPIKE-REPORT.md:80-95](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md#L80-L95), [spike/out/SPIKE-REPORT.md:107-111](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md#L107-L111), [spike/out/SPIKE-REPORT.md:184-191](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md#L184-L191)
- **Problem:** `flight_test.collect()` previously recorded `time.monotonic() - t0` while SITL ran at `--speedup=10`. All reported position-step rise/settling times (e.g., `0.128 s` rise, `0.203 s` settling) are wall-clock times, ~10× shorter than actual vehicle flight time (~1.2 s rise, ~2.0 s settling). (`flight_test.py:159` was patched at `22:55` to use `time_boot_ms`, but the report tables and sweep CSVs are unregenerated.)
- **Evidence:** [spike/out/run2/summary.txt](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/run2/summary.txt) shows `step_wall_s: 12.02`, `step_sim_s: 116.0` (`ratio: 9.65x`), while [spike/out/run2/step.csv](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/run2/step.csv) ends at `t = 11.997` (wall-clock) and reports `rise_s: 0.128`, `settling_s: 0.203`.
- **Smallest fix:** Either regenerate the position-sweep tables with the patched `flight_test.py` or multiply/re-label the existing tables as wall-clock at ~9.6×.

---

#### 7. **Medium** — `systemid_compare.py` fixed `1.0 s` window smears high-frequency exponential chirp *(OPEN in code)*
- **Location:** [spike/systemid_compare.py:44-68](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_compare.py#L44-L68)
- **Problem:** `chirp_response()` fits a single fixed-frequency sinusoid `f0` over a constant `1.0 s` window (`win = int(round(1.0 * fs))`). On ArduPilot's exponential chirp (`1–20 Hz` over `15 s`), instantaneous frequency sweeps ~`0.23 * f` Hz/s (~`3.5 Hz` across a `1 s` window at `15 Hz`), smearing gain and phase estimates at upper frequencies. (The `22:57` patch did fix the dead `analytic()` code/docstring and trimmed inactive `u == 0` samples.)
- **Evidence:** `systemid_compare.py:44` hardcodes `1.0 * fs`; `sidd.csv` has `1500` active samples spanning `1.00–15.99 s` across `1–20 Hz`.
- **Smallest fix:** Use frequency-scaled windows with a fixed cycle count (e.g. `win_s = max(0.25, 3.0 / f0)`) or a Welch/cross-spectral transfer-function estimate.

---

#### 8. **Medium** — `systemid_test.py` throttle-override loop drains at most one MAVLink message per `0.05 s` tick *(OPEN in code)*
- **Location:** [spike/systemid_test.py:127-136](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/systemid_test.py#L127-L136)
- **Problem:** Even at `speedup=1`, `request_streams(m)` requests `LOCAL_POSITION_NED` at 20 Hz plus `MAV_DATA_STREAM_ALL` at 10 Hz, and `STATUSTEXT` can arrive at any time. Calling `m.recv_match(..., blocking=False)` once per `time.sleep(0.05)` (20 Hz) allows packets to back up in the receive buffer so altitude feedback lags.
- **Evidence:** `systemid_test.py:128-136` has no inner drain loop (`while msg is not None`).
- **Smallest fix:** Drain all pending `LOCAL_POSITION_NED`/`STATUSTEXT` messages in an inner `while` loop each tick and act on the latest `LOCAL_POSITION_NED`.

---

#### 9. **Medium** — Documentation contradictions and stale numbers in `SPIKE-REPORT.md` *(OPEN in docs)*
- **Location:** [spike/out/SPIKE-REPORT.md:258,355,396,436,471-472](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/SPIKE-REPORT.md#L471-L472)
- **Problem:**
  - Lines `471–472` (Pitfall 9) state the rig "validates control, not GPS-denied estimation. Keep Gazebo/VIO for that lane," contradicting sections `266–360`.
  - Line `355` states `5.0 cm` RMS horiz for the 2 s flow-fallback dropout, contradicting line `296` and [spike/out/gps_suite_final/summary.csv:4](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/gps_suite_final/summary.csv#L4) (`0.064 m` = `6.4 cm`).
  - Line `258` cites linear-plant `0.18` overshoot as `61.4%` vs. `65.3%` at line `149`.
  - Line `436` drops the minus sign from `compare.json:15` (`-24.65` deg = phase **lead**), reporting `phase lag 24.7 deg`.
  - Line `396` reports `0.024 m/s` vs. `0.025 m/s` in `fw_reg_final/summary.json:10`.
- **Smallest fix:** Update Pitfall 9 and reconcile all five numbers after regenerating artifacts at `speedup=1`.

---

#### 10. **Low** — `FS_EKF_ACTION 1` in `regression.parm` is never loaded by `test_ekf_failsafe` *(OPEN in code/config)*
- **Location:** [spike/regression.parm:8](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/regression.parm#L8), [spike/scenario_runner.py:694](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/scenario_runner.py#L694)
- **Problem:** `test_ekf_failsafe` delegates to `scenario_runner.py`, which loads `spike.parm` + `vio_0ms.parm`, not `regression.parm`. It relies on Copter's compiled default `FS_EKF_ACTION=1`.
- **Evidence:** [spike/out/fw_reg_final/ekf_failsafe/ekf_failsafe/ekf_failsafe_dropout/sitl.log:8](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/fw_reg_final/ekf_failsafe/ekf_failsafe/ekf_failsafe_dropout/sitl.log#L8) lists `--defaults .../copter.parm,.../spike.parm,.../vio_0ms.parm`.
- **Smallest fix:** Set `FS_EKF_ACTION 1` explicitly in `vio.parm` (or note in `regression.parm` that `ekf_failsafe` uses `vio.parm`).

---

### Cross-Report Corrections / Removed False Positives
- **Contradiction between `hydrogen_5` and `hydrogen_cross` on `ekf_failsafe`:** `hydrogen_5` marked `ekf_failsafe` as "Sound" based on `vio.log:52-60`, missing that it only fired on a 2 s dropout because `scenario_runner.py` ran at `speedup=10` (covered in Finding 1).
- **Impractical fix removed (`hydrogen_6` Finding 1):** Scaling `delay_s` and loop period down by 10× (e.g., `0.1 ms` wall-clock sleep for 1 ms sim delay) is not reliable under Linux timer granularity; `speedup=1` is the only valid fix.
- **Already resolved in `22:55–22:57` code patches (no longer open in code):** `vio_inject.py` `EK3_SRC1_VELXY` strict-audit mismatch (`vio_inject.py:673-675`), `ekf_failsafe.json` upper-bound-only `"landed": 1` (`ekf_failsafe.json:25-28`), `latency_proxy.py` HoL blocking and `TCP_NODELAY` (`latency_proxy.py:51,66,80-113`), `latency_test.py` CLI defaults `--kp 0.2 --kd 1.0`, `systemid_test.py` `--axis` / empty-`rows` / `target_z`, and `firmware_regression.py` `--only` validation and doubled output directory.

### Sound Claims
- **Firmware regression isolation and 3 of 6 paths:** `rc_failsafe` (`SIM_RC_FAIL=1 -> RTL`), `battery_failsafe` (`SIM_BATT_VOLTAGE=9.0 -> LAND`), and `mode_transitions` (`LOITER`/`GUIDED`/`RTL`/`LAND`) each boot a fresh SITL with `--wipe-eeprom` and are backed by [fw_reg_final.log](file:///home/nnoot/src/ardupilot-pybullet-spike/spike/out/fw_reg_final.log).
- **MAVLink frames, signs, and masks:** `latency_test.py` (`VELOCITY_ONLY`, NED signs) and `rate_test.py` (`RATE_ONLY`, `time_boot_ms` sim-time logging) are sound.
- **SYSTEMID mode entry and SIDD parsing:** `GUIDED` takeoff → `STABILIZE` with RC throttle override → `SYSTEMID` (`SID_AXIS=7`) is legal per `ArduCopter/mode_systemid.cpp:101,235`, and `SIDD`/`SIDS` field parsing matches `ArduCopter/Log.cpp`.
