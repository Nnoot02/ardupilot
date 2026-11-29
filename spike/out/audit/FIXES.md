# Audit findings and disposition

Source: `spike/out/audit/hydrogen_*.md` and `spike/out/audit/neon_lead.md`.

| # | Finding | Disposition |
|---|---|---|
| 1 | VIO delay/dropout numbers were 10x clock artifacts | Fixed: `fly_vio` runs at speedup=1; all VIO suites regenerated; report/VIO design corrected. 2 s dropout now passes; 15 s no-flow is the failsafe case. |
| 2 | EKF failsafe suite used 2 s dropout at 1x (no longer triggers) | Fixed: `ekf_failsafe.json` uses 15 s dropout, duration 25. |
| 3 | SYSTEMID compared SIDD.Targ against an inner-loop step, and nonlinear vs linear plant | Fixed: `systemid_test.py` now logs `RATE.RDes`/`RATE.R`; `systemid_compare.py` uses those; default step is `rate_f450_nl/gain0.09`. |
| 4 | Step bandwidth used 0-100% formula on 10-90% rise | Fixed: numerical 10-90% second-order rise-time solve. |
| 5 | Latency rig ran at 10x, proxy head-of-line blocked, PM formula invalid | Fixed: speedup=1, timestamped queue + TCP_NODELAY, 20 s run; PM is labeled a proxy, step metrics primary. |
| 6 | `latency_test.py` defaults did not reproduce the reported gains | Fixed: defaults now Kp 0.2/Kd 1.0; final run records Kp/Kd (0.8/1.2 for the 1x run). |
| 7 | `firmware_regression` guided timeout read stale telemetry; arming ignored reason; raw bitmask in JSON | Fixed: drain to latest, peak-speed assertion, reason check, bool cast, LAND before disarm. |
| 8 | `fw_reg_final`/report stale after patches | Regenerated `fw_reg_final_1x` (6/6 pass); report updated. |
| 9 | `flight_test.collect` used wall-clock time at 10x | Fixed: `time_boot_ms` sim time; default step and report table updated; older sweep times labeled wall-clock. |
| 10 | Report contradictions/stale numbers | Corrected VIO/dropout/flow claims; remaining numbers reconciled after reruns. |
| 11 | 60 ms no-dropout VIO aborts SITL at arm | Reproduced; documented as unmeasurable, no performance claim. |
| 12 | `ekf_failsafe.json` threshold only had an upper bound | Fixed with `{"min":1,"max":1}`. |
| 13 | `vio_inject` strict audit rejected VELXY=5 | Fixed: accepts 5 or 6. |
| 14 | SYSTEMID fixed 1 s chirp window | Fixed: frequency-scaled windows. |
| 15 | SYSTEMID throttle loop drained one message per tick | Fixed: drains all pending messages. |
| 16 | `--axis` did not set `SID_AXIS` | Fixed: `PARAM_SET` before mode. |
| 17 | `FS_EKF_ACTION` in `regression.parm` not used by EKF suite | EKF suite uses Copter default 1; explicit set is a follow-up, not load-bearing. |
