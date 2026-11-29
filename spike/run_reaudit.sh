#!/usr/bin/env bash
set -u
cd /home/nnoot/src/ardupilot-pybullet-spike
mkdir -p spike/out/audit

agy --model=gemini-4-hydrogen-medium --print='You are Hydrogen re-auditor A. Read spike/AUDIT-BRIEF.md and spike/out/audit/FIXES.md. Verify the post-fix VIO claims only: spike/out/gps_suite_1x, spike/out/gps_envelope_1x_b, spike/out/flow15, spike/out/ekf15, spike/out/SPIKE-REPORT.md GPS/flow sections, and scenario_runner speedup. Are the numbers supported by the artifacts, and is any 10x artifact still presented as current? Report findings only with severity, path:line, evidence, smallest fix. Read-only; do not edit or run SITL.' > spike/out/audit/reaudit_vio.md 2>&1 &
p1=$!
agy --model=gemini-4-hydrogen-medium --print='You are Hydrogen re-auditor B. Read spike/AUDIT-BRIEF.md and spike/out/audit/FIXES.md. Verify the post-fix firmware, latency and SYSTEMID claims only: spike/out/fw_reg_final_1x/summary.json, spike/out/latency_1x_final/summary.json, spike/out/systemid_1x/compare.json, and the matching sections of spike/out/SPIKE-REPORT.md. Check that stale pre-fix artifacts are not cited, that the EKF test uses a 15 s dropout, and that the SYSTEMID comparison is not overclaimed. Report findings only with severity, path:line, evidence, smallest fix. Read-only; do not edit or run SITL.' > spike/out/audit/reaudit_core.md 2>&1 &
p2=$!
wait "$p1" "$p2"
echo DONE
wc -c spike/out/audit/reaudit_*.md
