# Audit brief: UAV SITL/PyBullet spike, original items 1-7

Repo: `/home/nnoot/src/ardupilot-pybullet-spike`
Report: `spike/out/SPIKE-REPORT.md`
Skill: `~/.hermes/profiles/internalos/skills/uav-simulation/references/ardupilot-json-pybullet.md`

## What the rig is

Real ArduPilot Copter firmware (`build/sitl/bin/arducopter`) driven by the
JSON SITL backend at `--speedup=10`, with a PyBullet F450 plant in
`spike/robot_spike.py`. No Gazebo, no ROS, no hardware. The original seven
items were: (1) GPS-denied EKF/VIO rig, (2) plant fidelity without a thrust
stand, (3) speedup fidelity, (4) inertia-only sensitivity, (5) firmware
behaviour regression, (6) companion latency injection, (7) SYSTEMID/AUTOTUNE
cross-check.

## Claims to audit

1. `spike/firmware_regression.py` passes six firmware paths: arming rejection
   below `BATT_ARM_VOLT`, GUIDED velocity timeout, RC failsafe to RTL,
   low-battery failsafe to LAND, mode transitions, and no-flow VIO dropout to
   LAND via `scenarios/ekf_failsafe.json`. It uses a fresh SITL per case.
2. `spike/latency_proxy.py` adds a fixed one-way delay in both directions
   between a companion and SITL TCP 5760. `spike/latency_test.py` runs a 50 Hz
   external PD position loop through it. Results in
   `spike/out/latency_final/summary.json`: PM estimate 65-66 deg from 0-20 ms,
   32.5 deg at 50 ms; 1-10 ms is below run-to-run spread.
3. `spike/systemid_test.py` runs SYSTEMID axis 7 (rate roll) at P=0.09 after a
   GUIDED takeoff and a STABILIZE transition with continuous RC throttle
   override. `spike/systemid_compare.py` reads the SIDD log; result in
   `spike/out/systemid_g009/compare.json`: -3 dB at 6.8 Hz, gain peak 2.18 at
   4.5 Hz, scripted step implies 11.7 Hz, ratio 0.58.
4. VIO/flow claims in `spike/out/SPIKE-REPORT.md` and `VIO-DESIGN.md`:
   flow+range fallback survives a 5 s VIO dropout at 40 ms delay, and 50 ms
   delay is the practical ceiling while 60 ms fails.

## Audit focus

- Test validity: are the checks measuring what they claim, or passing for the
  wrong reason (e.g. mode change rejected, process killed, threshold loose,
  metric computed over the wrong phase)?
- Reproducibility: are seeds, params, paths, ports, and cleanup deterministic?
  Any stale state between tests, undeclared dependencies, or results that
  cannot be regenerated from the committed scripts?
- Claims vs evidence: any number in the report not supported by the named
  artifact, any causal claim stronger than the experiment, or any known
  failure presented as success.
- Code defects: races in the latency proxy, blocking/port conflicts, silent
  exceptions, wrong MAVLink fields/masks, unit or sign errors, or a test that
  would pass if the firmware did nothing.
- Scope: do not ask for Gazebo, hardware, thrust-stand data, or new simulator
  features. This audit is about the seven items as delivered.

## Output

Findings only, ordered by severity. For each: severity (blocker / high /
medium / low), `path:line`, the exact problem, the evidence, and the smallest
fix. If a claim is sound, say so briefly. Do not edit files. Do not run SITL or
start processes; this is a read-only audit.
