### Findings

1. **Medium** — `spike/systemid_compare.py:56` (`t = t - t[0]`)
   - **Problem:** `chirp_response()` shifts `rate.csv` timestamps by `-t[0]`, misaligning `RATE.RDes`/`RATE.R` against `SIDD.F` by 7.11 s.
   - **Evidence:** `spike/systemid_test.py:110` already writes `rate.csv` `time_s` relative to `mode_start_us` (SYSTEMID entry), so `spike/out/systemid_1x/rate.csv` spans `-7.11` to `31.99` s while `spike/out/systemid_1x/sidd.csv` active chirp spans `1.0025` to `15.9913` s. Subtracting `t[0]` (`-7.11`) shifts `rate.csv` by `+7.11` s before `np.interp(t, t_s, f_s)` (`spike/systemid_compare.py:57-59`), selecting pre-SYSTEMID takeoff/stabilize samples (`-6.11` to `+8.88` s, 949 rows) and pairing them with the wrong chirp frequencies—producing the non-monotonic curve and `f3db_hz: 1.429` in `spike/out/systemid_1x/compare.json:133-136`. `spike/out/SPIKE-REPORT.md:418-423` does not overclaim the result (it marks it inconclusive and unused), but attributes the noise to SYSTEMID being "less controlled" rather than this time-alignment bug.
   - **Smallest fix:** Remove `t = t - t[0]` at `spike/systemid_compare.py:56` (when `mode_start_us` is present in `rate.csv`, `t` is already on the same `mode_start_us` clock as `sidd.csv`), and re-run `systemid_compare.py` on `spike/out/systemid_1x/sidd.csv`.

---

### Verified Sound

- **No stale pre-fix artifacts cited:** `spike/out/SPIKE-REPORT.md:497-504` cites only `spike/out/fw_reg_final_1x/summary.json`, `spike/scenarios/ekf_failsafe.json`, `spike/out/latency_1x_final/summary.json`, and `spike/out/systemid_1x/compare.json` (no references to `fw_reg_final`, `fw_reg_1x`, `latency_final`, or `systemid_g009`).
- **Firmware regression & 15 s EKF dropout:** `spike/out/fw_reg_final_1x/summary.json:1-32` matches `spike/out/SPIKE-REPORT.md:373-380`. `spike/scenarios/ekf_failsafe.json:17-28`, `spike/out/fw_reg_final_1x/ekf_failsafe/summary.csv:2`, and `spike/out/fw_reg_final_1x/ekf_failsafe/ekf_failsafe_dropout/vio.log:86-120` confirm a 15.0 s no-flow VIO dropout (`t+4.00s` to `t+19.00s`), `EKF Failsafe: changed to Land Mode`, and `landed=1`.
- **Companion latency:** `spike/latency_proxy.py:80-113` uses timestamped queues with `TCP_NODELAY=1`. All table values in `spike/out/SPIKE-REPORT.md:394-405` match `spike/out/latency_1x_final/summary.json:1-68` (`kp=0.8`, `kd=1.2`), and `pm_deg_est` is explicitly qualified as a damping proxy rather than a delay-inclusive phase margin.
- **SYSTEMID non-overclaim:** `spike/out/SPIKE-REPORT.md:418-423,504` explicitly marks `spike/out/systemid_1x/compare.json` as inconclusive and excludes it from evidence.
