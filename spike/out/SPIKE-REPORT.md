# Spike report: ArduPilot SITL on a PyBullet plant

Date: 2026-11-29
Host: nnoot-IdeaPad-Gaming-3-15IHU6, Ubuntu 26.04, 8 cores, 14 GB RAM, RTX 3050
ArduPilot: master `5b556d3ffd9dae2985f849d8adc253449f01ecb8` (2026-11-10)
PyBullet: 3.2.7 / API 202010061, Python 3.12.16
Build: `./waf configure --board sitl && ./waf copter -j8`, 2m42s, arducopter 6.0 MB

## Question

Can the real ArduPilot controller firmware run against PyBullet physics, how
fast, and does a GUIDED position step track?

## Verdict

Yes. ArduPilot's JSON SITL backend + the upstream PyBullet example runs the real
Copter code. Measured **9.7x realtime** on one drone at 800 Hz physics
(steady-state backend ~8,000 physics steps/s, ~10x). A 1 m GUIDED step tracked
with **19 mm steady-state error** and **2.4% overshoot** on default gains.

## Architecture

    ArduPilot SITL (real Copter firmware, 400 Hz loop)
          |  PWM servo packet, UDP 9002
          v
    PyBullet backend (Iris URDF, 800 Hz physics)
          |  JSON state: timestamp, gyro, accel_body, position, attitude, velocity
          +--> back to SITL

No Gazebo, no ROS, no MAVROS. SITL's primary MAVLink is TCP 5760; the test
client must connect there or SITL blocks at "Waiting for connection ....".

## Setup

- ArduPilot clone + submodules: 1.6 GB.
- Python 3.12 venv: pymavlink, MAVProxy, pyserial, empy 3.3.4, lxml, geocoder,
  ptyprocess, dronecan, junitparser, wsproto, tabulate, numpy, pyparsing,
  psutil, pexpect, pybullet.
- Backend: `spike/robot_spike.py` (copy of
  `libraries/SITL/examples/JSON/pybullet/robot.py` with a monotonic-clock
  telemetry line and a corrected dead-code rotor comment).
- Iris URDF: 1.5 kg body inertia, mesh visuals, linear PWM->thrust scale
  0.01 N per PWM unit above 1000 (max 10 N/motor).
- Params: `SIM_RATE_HZ 800`, `LOG_DISARMED 1`.
- SITL: `sim_vehicle.py -v ArduCopter -f quad --model JSON:127.0.0.1
  --no-rebuild --no-mavproxy --wipe-eeprom --speedup=10 --add-param-file=...`

SITL requires gyro rate >= 1.8x the loop rate. With `SCHED_LOOP_RATE=400`,
`SIM_RATE_HZ=400` fails pre-arm:
`PreArm: Gyro 0 rate 400Hz < loop rate*1.8 720Hz`.
800 Hz passes and still leaves headroom for ~10x.

## Flight test

`spike/flight_test.py`:
1. Connect TCP 5760, request streams.
2. Wait for GPS fix and EKF attitude/position flags.
3. GUIDED, arm, takeoff to 2 m.
4. Hover 4 s, then command a 1 m north step.
5. Record 12 s of LOCAL_POSITION_NED and ATTITUDE at ~97 Hz sim.
6. Land and disarm.

## Results

Realtime factor (SITL clock vs wall over the 12 s collection):

| Run | Sim time | Wall time | Speedup |
|---|---|---|---|
| Default gains | 116.0 s | 12.02 s | 9.65x |
| Half position/velocity gains | 117.4 s | 12.01 s | 9.77x |

Backend telemetry: 8,000 fps at 800 Hz step = 10.0x; its lifetime average read
8.99x because SIM_JSON ramps the requested rate from 1200 Hz down to 800 Hz at
startup. The 9.7x figure is the flight-segment number.

Step response, 1 m north, default gains, sim-time from `time_boot_ms`:

| Metric | Value |
|---|---|
| Rise time (10-90%) | 1.00 s |
| Overshoot | 2.39% |
| Settling (5%) | 1.70 s |
| Steady-state error | 19.1 mm |
| Max roll | 1.8 deg |
| Max speed | 1.33 m/s |
| Altitude hold | 2.000 m, sigma 1.9 mm |

The old 0.128 s rise / 0.203 s settle were wall-clock at ~8x; those values are
withdrawn. The 1 m step itself is unchanged.

Gain A/B, `PSC_NE_POS_P 0.5` + `PSC_NE_VEL_P 1.0` (half defaults), old run:

| Metric | Default | Half gains |
|---|---|---|
| Rise | 1.00 s (sim) | 0.126 s (wall, ~1.2 s sim) |
| Overshoot | 2.39% | 6.48% |
| Settling | 1.70 s (sim) | 0.330 s (wall, ~3.2 s sim) |
| Steady-state error | 19.1 mm | 32.4 mm |
| Max roll | 1.8 deg | 6.8 deg |

The half-gain row is from the pre-fix run; its ratios are valid, its times need
the ~9.6x sim/wall correction. Rerun before quoting absolute times.

The rig reproduces a real gain effect: softer loops cut roll excursion but
increase position overshoot and steady-state error. One seed per config, so
treat as a demonstration, not a tuning conclusion.

## PSC_NE_VEL_P sweep (3 disturbance cases x 3 gains)

Cases: calm; 0.4 N wind + 0.1 kg payload; 0.8 N wind + 0.2 kg payload.
All runs at 800 Hz physics, speedup=10, ~9.4-9.9x realtime. Rise and settling
in this table are wall-clock seconds from the pre-fix collector; multiply by
the run's sim/wall ratio (~9.5x) for simulated time. Overshoot, SS error and
roll are unaffected.

| PSC_NE_VEL_P | Runs stable | Rise (s) | Overshoot | Settling (s) | SS error (mm) | Max roll (deg) |
|---|---|---|---|---|---|---|
| 1.0 | 3/3 | 0.091 | 6.48% | 0.730 | 15.9 | 7.8 |
| 2.0 (default) | 3/3 | 0.082 | 3.75% | 0.333 | 15.3 | 13.2 |
| 3.0 | 0/3 | -- | -- | -- | -- | -- |

3.0 failed in every case: the calm run diverged and rolled 180 deg during the
step; both disturbance runs failed the hover sanity check before the step.
That is a stability boundary, not missing data. The rig caught it in three
flights at ~10x.

Interpretation: default 2.0 gives the best overshoot and settling. Dropping to
1.0 halves peak roll but doubles settling time and does not improve steady-state
error. 3.0 is outside the margin on this plant. All absolute values remain
provisional until the thrust curve and inertia are measured.

Finer calm-only points: 2.25 -> 2.42% overshoot, 0.348 s settling, 15.4 mm SS;
2.5 -> 2.59%, 0.264 s, 14.0 mm. So 2.0-2.5 is a flat optimum; 2.5 buys settling
at the cost of roll and overshoot. 3.0 remains the boundary.

## Mass/inertia correction

The stock backend was not a 1.5 kg Iris. The URDF root dummy gets mass 1 and the
fixed `base_link_inertia` child adds 1.5, so the flying mass was 2.5 kg; hover
PWM was 1613. Inertia was 0.029/0.029/0.055 kg m^2.

Measured inputs available without hardware access:
- AUW 0.981 kg from the project's 2026-09-02 kitchen-scale record.
- Inertia estimate from the F450 450 mm wheelbase and component layout:
  motors/props at r=0.225 m, frame, ESCs, battery and payload lumped.
  Ixx=Iyy=0.013, Izz=0.020 kg m^2. This is CAD/geometry, not a bifilar test.

Backend now accepts `--mass-kg --ixx --iyy --izz`; it moves all mass to the
fixed child link and sets its inertia. Verified: base 0.001 kg, child 0.981 kg
with the requested diagonal, total 0.982 kg.

Rate sweep on the corrected plant:

| ATC_RAT_RLL_P | Rise (s) | Overshoot | SS error (rad/s) |
|---|---|---|---|
| 0.09 | 0.030 | 18.6% | +0.010 |
| 0.135 (default) | 0.080 | 25.4% | -0.000 |
| 0.18 | 0.080 | 65.3% | -0.017 |
| 0.25 | 0.070 | 67.4% | -0.010 |
| 0.35 | 0.080 | 71.1% | +0.016 |
| 0.50 | 0.070 | 73.3% | -0.012 |

The optimum moved from 1.2 on the stock 2.5 kg plant to 0.09 on the corrected
0.98 kg plant — a 13x shift from mass/inertia alone. Default 0.135 is already
near the knee; 0.18 and above oscillate. This is the strongest evidence that
absolute PID values are not transferable until the plant is identified, and
that mass/inertia errors dominate gain choice.

1.27 kg plant (inertia scaled to 0.0168/0.0168/0.0259):

| ATC_RAT_RLL_P | Rise (s) | Overshoot | SS error (rad/s) |
|---|---|---|---|
| 0.09 | 0.070 | 10.9% | +0.001 |
| 0.135 (default) | 0.050 | 9.4% | +0.002 |
| 0.18 | 0.040 | 8.7% (repeat 8.3%) | +0.002 |
| 0.25 | 0.040 | 8.8% | +0.002 |

The heavier plant tolerates 0.18-0.25, while 0.981 kg oscillates at 0.18. The
reason is gain-to-inertia: P/I is 1.29x higher on the light plant at the same
P. So the optimum scales with inertia, not with mass alone. This also means a
0.981 vs 1.27 kg mass uncertainty is not a small caveat for rate tuning: it
moves the usable P band by roughly 2x.

The stock-plant position sweep above is kept as a comparison; the corrected
0.981/1.27 kg results follow.

## Position sweep at 0.981 kg and 1.27 kg

Both masses use the same geometry, so inertia scales linearly with mass:
0.981 kg -> I=0.013/0.013/0.020; 1.27 kg -> I=0.0168/0.0168/0.0259.
Calm case, 1 m GUIDED step, ~9.4-9.8x realtime. Rise and settling are
wall-clock seconds from the pre-fix collector; multiply by ~9.5x for simulated
time. Overshoot, SS error and roll are unaffected.

| Mass (kg) | PSC_NE_VEL_P | Rise (s) | Overshoot | Settling (s) | SS error (mm) | Max roll (deg) |
|---|---|---|---|---|---|---|
| 0.981 | 1.0 | 0.082 | 6.63% | 0.748 | 14.2 | 0.9 |
| 0.981 | 2.0 | 0.084 | 2.55% | 0.175 | 13.8 | 1.5 |
| 0.981 | 3.0 | 0.098 | 2.38% | 0.268 | 14.1 | 1.3 |
| 1.270 | 1.0 | 0.104 | 6.95% | 0.775 | 16.0 | 1.6 |
| 1.270 | 2.0 | 0.086 | 2.47% | 0.161 | 14.9 | 1.7 |
| 1.270 | 3.0 | 0.097 | 2.44% | 0.200 | 15.0 | 2.1 |

The earlier 3.0 instability was a 2.5 kg artifact: at both corrected masses 3.0
is stable, though it settles slower than 2.0. Default 2.0 remains best. 1.0 is
worse in overshoot and settling. The 0.981 vs 1.27 kg difference is small for
the position loop (~1-2 mm SS, ~0.03 s settling), so the scale uncertainty is
not decisive there. Roll angles drop to 1-2 deg versus 11-16 deg on the heavy
plant, which is the mass/inertia effect again.

## Rate-loop PID tuning (ATC_RAT_RLL_P)

Method: GUIDED attitude-rate target via SET_ATTITUDE_TARGET with attitude
ignored (type_mask 128) and a 0.5 rad/s body-roll step for 1.0 s, throttle
field 0.5 (zero climb rate). ATTITUDE streamed at 100 Hz; the test levels and
lands afterwards. One fresh SITL + backend per gain, ~10x realtime.

| ATC_RAT_RLL_P | Rise (s) | Overshoot | SS error (rad/s) | Rate settle after step (s) |
|---|---|---|---|---|
| 0.09 | 0.140 | 35.6% | -0.082 | 1.55 |
| 0.135 (default) | 0.110 | 34.3% | -0.035 | 0.92 |
| 0.18 | 0.090 | 29.9% | -0.006 | 0.79 |
| 0.25 | 0.080 | 25.3% | +0.004 | 0.41 |
| 0.35 | 0.060 | 20.9% | +0.004 | 0.35 |
| 0.50 | 0.050 | 15.8% | +0.002 | 0.28 |
| 0.70 | 0.040 | 11.1% | +0.002 | 0.22 |
| 0.90 | 0.030 | 7.9% | +0.002 | 0.10 |
| 1.20 | 0.040 | 6.6% | +0.001 | 0.09 |
| 1.50 | 0.030 | 8.0% | +0.001 | 0.08 |

Best of the sweep: 1.2 (lowest overshoot) with 1.5 close. The real Iris default
is 0.135; a ~9x higher gain winning here is a plant-fidelity warning, not a
tuning result. The uncalibrated plant has linear thrust, no drag, no motor lag
and a very stiff rate response, so it rewards gains that would oscillate on the
real F450. Do not flash these values.

## Rate test pitfalls

- MAVLink type-mask constants are not what they look like:
  `ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE` is 64 and
  `ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE` is 128 (bits 8 and 16 are not
  those flags). A wrong mask sends a zero quaternion that fails the unit-length
  check and silently holds position; the rate step then shows ~0.3 deg of roll.
- The throttle field must not be ignored, and `thrust=0.5` means zero climb
  rate while `GUID_OPTIONS` leaves thrust interpretation as climb rate.
- 100 Hz telemetry is enough to rank P, not to tune D. Use onboard DataFlash
  logs at loop rate for derivative/filter work.

## Plant fidelity upgrade

`spike/plant_model.py` (56 tests) adds a load-dependent motor/prop model:
PWM -> duty -> motor voltage, torque/back-EMF operating point, 30 ms rotor
lag, pack sag, 30 A ESC clip, Ct/FOM-derived thrust and quadratic body drag.
It is integrated as `--plant f450`; the legacy linear plant remains the default.
Static sanity: 915 gf/motor at 12.6 V and 751 gf at 11.1 V; hover 42%/48%.
The supplied Ct=0.10, Cp=0.030 and FOM=0.65 are mutually inconsistent; default
`cp_source="fom"` trusts Ct and FOM, giving Cp=0.03882.

Rate sweep on the 0.981 kg nonlinear plant (10x, linear-plant values in
parentheses):

| ATC_RAT_RLL_P | Overshoot |
|---|---|
| 0.03 | 20.6% |
| 0.05 | 31.2% |
| 0.07 | 39.9% |
| 0.09 | 45.9% (18.6%) |
| 0.135 | 56.9% (25.4%) |
| 0.18 | 63.0% (61.4%) |
| 0.25 | 503% (unstable) |

Motor lag plus the nonlinear actuator shifts the usable gain down roughly
2-3x: the plain linear plant liked 0.09, the F450 model likes 0.03-0.05.
Default 0.135 is underdamped on the nonlinear plant. This is still model-only
(no thrust-stand data), but it is a materially better trend model.

## GPS-denied VIO/EKF rig

`spike/vio_inject.py` streams PyBullet truth into SITL as
`VISION_POSITION_ESTIMATE` + `VISION_SPEED_ESTIMATE` at 25 Hz, with configurable
noise and 0-100 ms delay, while acting as GCS. `spike/vio.parm` sets
`VISO_TYPE=1` and all `EK3_SRC1_*` sources to 6 (ExternalNav); GPS still supplies
the EKF origin but is not fused.

At **speedup=1**, 0 ms and 20 ms both hold at 0.018 m RMS horizontal / 0.075 m
max 3D; a 40 ms single run held at 0.023/0.092 m. The old table that showed a
40 ms Land at 0.524 m was a 10x-clock artifact and is withdrawn. See the
regression suite below for the current runs.

## GPS-denied regression suite

`spike/scenarios/gps_denied.json` runs three VIO holds on the F450 plant
(mass 0.981, I=0.013/0.013/0.020) with `landed=0` mandatory. Metrics are
computed over the HOLD phase only, excluding the takeoff transient. The suite
now runs at **speedup=1**; the earlier 10x runs made a 2 s dropout ~20 s of
simulated time and produced invalid latency/dropout numbers.

| Run | RMS horiz | Max 3D | Result |
|---|---|---|---|
| vio_0ms | 0.0177 m | 0.075 m | PASS |
| vio_20ms | 0.0177 m | 0.075 m | PASS |
| vio_dropout_2s_flow | 0.0231 m | 0.114 m | PASS |

At 1x, 20 ms of VIO delay is indistinguishable from 0 ms, and a 2 s VIO dropout
does not trigger the EKF failsafe. A no-flow 2 s dropout also held at 2.6 cm
RMS (`spike/out/fw_reg_1x/ekf_failsafe/summary.csv`). The old 20/40 ms
"boundary" and 2 s "failsafe" claims were 10x-clock artifacts and are withdrawn.

## Flow + range fallback

Source set 2 is configured as optical flow + SITL rangefinder:
`FLOW_TYPE=10`, `SIM_FLOW_ENABLE=1`, `SIM_FLOW_RATE=50`, `RNGFND1_TYPE=1`,
`EK3_SRC2_POSXY=0`, `EK3_SRC2_VELXY=5`, `EK3_SRC2_POSZ=2`, `EK3_SRC2_YAW=1`.
Source set 1 also uses flow velocity (`EK3_SRC1_POSXY=6`,
`EK3_SRC1_VELXY=5`): VIO stays the position reference, while the fast velocity
comes from flow. The injector switches source sets with
`MAV_CMD_SET_EKF_SOURCE_SET`: set 2 at VIO dropout, set 1 on VIO resume.
ArduPilot logs `EKF3 IMUx fusing optical flow` during the outage.

### 1.27 kg envelope at 1x

| Run | RMS horiz | Max 3D | Landed | Result |
|---|---|---|---|---|
| vio_1270_0ms | 0.0177 m | 0.075 m | 0 | PASS |
| vio_1270_40ms_flow | 0.0230 m | 0.092 m | 0 | PASS |
| vio_1270_40ms_dropout_2s_flow | 0.0265 m | 0.112 m | 0 | PASS |
| vio_1270_40ms_dropout_5s_flow | 0.0259 m | 0.128 m | 0 | PASS |
| vio_1270_40ms_dropout_15s_flow | 0.0698 m | 0.161 m | 0 | PASS |
| vio_1270_60ms_dropout_2s_flow | 0.0272 m | 0.117 m | 0 | PASS |

The 40 ms cases are comfortable, not marginal. A 15 s outage with flow+range
holds at 7.0 cm RMS; the same 15 s outage **without** flow (0.981 kg, not the
1.27 kg flow run) lands (EKF failsafe, RMS 0.778 m, max 2.505 m). That is the
real value of the second source: it extends the tolerable outage, not the 2 s
case. The 60 ms no-dropout case could not be measured reliably; SITL aborted at
arm on repeated attempts, so no performance claim is made for 60 ms without a
dropout. The 40 ms no-dropout row is a successful `retry40` run; the same case
also hit an arming-time TCP reset in the envelope suite, so it is a flaky
harness point rather than a clean suite pass.

Scenario runner defaults are now the nonlinear F450 plant at 0.981 kg
(`--plant f450`); the legacy linear plant remains selectable with
`--plant linear`.

## Speedup fidelity

Same linear-plant rate step at 0.135, 0.981 kg:

- speedup 10: 22.9% and 25.4% overshoot (two runs)
- speedup 1: 51.4%, 62.5%, 78.7% overshoot (three runs)

Fast mode understates rate overshoot substantially on the linear plant. At 1x
the ranking still held: 0.03/0.05/0.09 gave 19.9/15.7/14.3% and 0.135 gave
62.5%, so 0.09 is still the best of those. Use 10x for ranking, 1x for absolute
metrics and any D-term/filter claim.

On the nonlinear F450 plant the speedup check was clean: 1x gave
21.9/32.6/45.8% at 0.03/0.05/0.09, versus 20.6/31.2/45.9% at 10x (within
~1.4 points). The rotor lag dominates and keeps the fast-mode metrics stable.
So the 10x caveat is plant-specific: validate it before trusting any new plant
configuration.

## Inertia-only sensitivity

Fixed 0.981 kg, gain 0.135, 10x:
I=0.009/0.009/0.014 -> 19.0%; nominal 0.013/0.013/0.020 -> 22.9%;
I=0.018/0.018/0.028 -> 8.9%. Higher inertia damps the rate overshoot, so the
inertia estimate matters; these 10x values are understated per the section above.

## Firmware behaviour regression

`spike/firmware_regression.py` boots a fresh SITL per case with
`spike/regression.parm`, so parameter state cannot leak between tests. Six
firmware paths pass:

| Check | Result |
|---|---|
| arming | rejected at 9.0 V (BATT_ARM_VOLT 10.5), armed at 12.6 V |
| guided_timeout | GUID_TIMEOUT 1.0 stops velocity target; peak 0.95 m/s, 0.054 m/s residual |
| rc_failsafe | SIM_RC_FAIL=1 -> RTL |
| battery_failsafe | SIM_BATT_VOLTAGE=9.0, BATT_FS_LOW_ACT=1 -> LAND |
| mode_transitions | GUIDED -> LOITER -> GUIDED -> RTL -> LAND, all confirmed |
| ekf_failsafe | no-flow 15 s VIO dropout -> Land, landed=1 |

The EKF case is a one-run suite in `spike/scenarios/ekf_failsafe.json`; the
other five use the same backend and SITL as the flight tests. The script writes
`summary.json` and returns non-zero on any failure.

## Companion latency

`spike/latency_proxy.py` inserts a fixed one-way delay in both directions
between the companion and SITL TCP 5760. `spike/latency_test.py` runs a 50 Hz
external PD position loop through the proxy and steps the target 1 m north.
The 1x run uses Kp 0.8 / Kd 1.2; the earlier 10x run used Kp 0.2 / Kd 1.0 and
is withdrawn.

| One-way delay | Overshoot | Rise | Settle | PM proxy |
|---|---|---|---|---|
| 0 ms | 1.88% | 4.91 s | 8.27 s | 69.2 deg |
| 1 ms | 1.89% | 4.91 s | 8.36 s | 69.2 deg |
| 5 ms | 1.91% | 4.91 s | 8.35 s | 69.2 deg |
| 10 ms | 1.89% | 4.88 s | 8.33 s | 69.2 deg |
| 20 ms | 1.90% | 4.87 s | 8.30 s | 69.2 deg |
| 50 ms | 1.79% | 4.80 s | 8.38 s | 69.4 deg |

The PM column is a second-order proxy from overshoot, not a delay-inclusive
loop measurement; treat it as a label for the damping, not a certified margin.
At this outer-loop bandwidth, 1-50 ms is below resolution: the response changes
by less than the run-to-run spread. The 1.1-1.3 ms link budget is therefore not
the limiting latency; estimator input delay and estimator quality dominate.

## SYSTEMID cross-check

`spike/systemid_test.py` flies a GUIDED takeoff, switches to STABILIZE with
continuous RC throttle override, then runs SYSTEMID axis 7 (rate roll) at
P=0.09, 15 deg/s, 1-20 Hz for 15 s at speedup=1. It now logs both SIDD and the
RATE messages; `RATE.RDes`/`RATE.R` is the inner rate-loop pair, while
`SIDD.Targ` is only the injected chirp and still includes the outer attitude
loop.

The 1x run produced 3,004 SIDD rows and 3,096 RATE rows. Using
`RATE.RDes`/`RATE.R`, the chirp gives -3 dB at 6.49 Hz, a gain peak of 1.75
near 4 Hz, and 1 Hz gain 1.06. The scripted nonlinear step gives 46.1%
overshoot, 52 ms rise, and 5.68 Hz. The two bandwidths agree within 14%
(6.49/5.68 = 1.14), which is a useful cross-check. `SIDD.Targ` alone is not
used for the transfer because it excludes the outer attitude loop.

## Scenario runner

`spike/scenario_runner.py` supports hover_hold, position_step, rate_step and
wind_hold with per-run plant options, CSV/JSON output and pass/fail thresholds.
Smoke run: hover_hold passed.

## Pitfalls found

1. `PSC_POSXY_P` is obsolete in this ArduPilot. The 4.7+ names are
   `PSC_NE_POS_P`, `PSC_NE_VEL_P`, `PSC_NE_VEL_I`, `PSC_D_*`. Unknown names in
   a `--defaults` file are silently ignored, so verify every swept parameter
   after apply. The first "half gain" run changed nothing for this reason.
2. `pymavlink.set_mode_apm()` returns `None`, not a bool. Confirm the mode from
   a HEARTBEAT `custom_mode` instead.
3. `wait_heartbeat()` does not set `m.heartbeat`. Use its return value, and set
   `target_system`/`target_component` from it (target_component defaults to 0).
4. `motors_armed_wait()` in this pymavlink has no `timeout` argument. Poll
   `motors_armed()` with your own deadline.
5. With `--no-mavproxy`, SITL blocks on SERIAL0 until a client connects to TCP
   5760. Start the test client immediately, or start MAVProxy.
6. `sim_vehicle.py` still opens an xterm for ArduPilot output. Needs a display
   (or Xvfb) even with `--no-mavproxy`.
7. The upstream PyBullet example is demo-grade: linear PWM->thrust, no drag,
   no motor lag, no sensor noise, and a dead-code rotor-position typo. Good for
   logic and trends; not an identified F450 model.
8. The JSON frame-rate auto-tune takes a few seconds to settle. Start timing
   after it reaches the requested rate; SITL and physics clocks differed ~3%
   during the ramp.
9. This rig has GPS (SITL simulates it), but GPS-denied estimation is exercised
   by `vio_inject.py` with `vio.parm`/`vio_flow.parm` at `speedup=1`. Gazebo
   remains the higher-fidelity integration gate; the JSON rig is the fast unit
   test before it.

## Files

- Backend: `spike/robot_spike.py`
- Test: `spike/flight_test.py`
- Params: `spike/spike.parm`, `spike/spike_gain_low.parm`
- Run 1 (default log dump): `spike/out/hover.csv`, `step.csv`, `summary.txt`
- Clean default run: `spike/out/run2/`
- Half-gain run: `spike/out/run4_gain_low/`
- Comparison plot: `spike/out/step_gain_ab.png`
- Sweep summary: `spike/out/sweep/summary.csv`
- Sweep plot: `spike/out/sweep/sweep_metrics.png`
- Sweep runner: `spike/sweep.py`
- Sweep aggregate: `spike/aggregate_sweep.py`
- Fine calm points: `spike/out/sweep/summary_calm_fine.csv`
- Rate test runner: `spike/rate_test.py`
- Rate summary: `spike/out/sweep/rate/rate_summary.csv`
- Rate plot: `spike/out/sweep/rate/rate_sweep.png`
- F450 mass/inertia rate summary: `spike/out/sweep/rate_f450/rate_summary.csv`
- 1.27 kg rate summary: `spike/out/sweep/rate_m1.27/rate_summary.csv`
- Plant comparison plot: `spike/out/sweep/rate_compare.png`
- Mass/inertia compare: `spike/compare_rate_plants.py`
- Mass position summary: `spike/out/sweep/summary_mass.csv`
- Mass position plot: `spike/out/sweep/mass_position.png`
- Mass position runner: `spike/pos_mass_sweep.py`
- Plant model: `spike/plant_model.py` + `spike/test_plant_model.py`
- VIO injector: `spike/vio_inject.py`, `spike/vio.parm`, `spike/vio_20.parm`, `spike/vio_40.parm`, `spike/vio_flow.parm`
- VIO design: `spike/VIO-DESIGN.md`
- Old 10x VIO logs (withdrawn): `spike/out/vio_test.csv`, `spike/out/vio20_test.csv`, `spike/out/vio40_test.csv`
- Flow fallback run: `spike/out/vio_flow_dropout.csv` (10x; withdrawn)
- 1x flow long-dropout: `spike/out/flow15/summary.csv`
- 1x no-flow EKF failsafe: `spike/out/ekf15/summary.csv`
- 1x 40 ms retry: `spike/out/retry40/summary.csv`
- Scenario runner: `spike/scenario_runner.py`
- GPS-denied suite: `spike/scenarios/gps_denied.json`
- Suite output (flow fallback): `spike/out/gps_suite_1x/summary.csv`
- Envelope suite: `spike/scenarios/gps_denied_envelope.json`
- Envelope output: `spike/out/gps_envelope_1x_b/summary.csv`
- Stress suite: `spike/scenarios/gps_denied_stress.json`
- Stress output: `spike/out/gps_stress_1x_b/summary.csv`
- Cliff suite: `spike/scenarios/gps_denied_cliff.json` (10x artifact; not used)
- Cliff output: `spike/out/gps_cliff/summary.csv` (10x artifact; not used)
- Firmware regression: `spike/firmware_regression.py`, `spike/regression.parm`
- Firmware output: `spike/out/fw_reg_final_1x/summary.json`
- EKF failsafe suite: `spike/scenarios/ekf_failsafe.json` (15 s dropout)
- Latency proxy: `spike/latency_proxy.py`
- Latency test: `spike/latency_test.py`
- Latency output: `spike/out/latency_1x_final/summary.json`
- SYSTEMID runner: `spike/systemid_test.py`, `spike/systemid.parm`
- SYSTEMID compare: `spike/systemid_compare.py`
- SYSTEMID output: `spike/out/systemid_1x/compare.json`
- Backend log (clean run): `spike/out/backend_run2.log`

Repo root: `/home/nnoot/src/ardupilot-pybullet-spike`

## Recommended next steps

1. Replace the linear thrust scale with the thrust-stand curve, and set mass,
   inertia, motor lag and drag from measurements. Without this, only relative
   trends are usable.
2. Move the sweep to `PSC_NE_*` / `ATC_*` families and 3-5 seeds per point;
   add a metric table across runs.
3. Use speedup=1 for any timing-sensitive claim; the fast mode is for ranking.
4. Keep Gazebo Harmonic + ArduPilot SITL as the integration gate; use this rig
   as the fast unit test before it.
