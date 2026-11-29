#!/usr/bin/env bash
set -u
cd /home/nnoot/src/ardupilot-pybullet-spike
mkdir -p spike/out/audit

agy --model=gemini-4-hydrogen-medium --print='You are Hydrogen auditor 1. Read spike/AUDIT-BRIEF.md. Audit only item 5, the firmware behaviour regression suite (spike/firmware_regression.py, spike/regression.parm, spike/scenarios/ekf_failsafe.json, spike/out/fw_reg_final*/). Find tests that pass for the wrong reason, missing coverage, stale state, races, loose thresholds, or claims not supported by the logs. Report findings only: severity, path:line, problem, evidence, smallest fix. If a claim is sound, say so briefly. Read-only; do not edit or run SITL.' > spike/out/audit/hydrogen_5.md 2>&1 &
p1=$!
agy --model=gemini-4-hydrogen-medium --print='You are Hydrogen auditor 2. Read spike/AUDIT-BRIEF.md. Audit only item 6, the companion latency rig (spike/latency_proxy.py, spike/latency_test.py, spike/out/latency_final/summary.json). Check the proxy delay semantics, whether the 50 Hz external loop and PM estimate actually measure companion latency, sign/unit errors, and whether 1-10 ms claims are supported. Report findings only: severity, path:line, problem, evidence, smallest fix. If a claim is sound, say so briefly. Read-only; do not edit or run SITL.' > spike/out/audit/hydrogen_6.md 2>&1 &
p2=$!
agy --model=gemini-4-hydrogen-medium --print='You are Hydrogen auditor 3. Read spike/AUDIT-BRIEF.md. Audit only item 7, the SYSTEMID cross-check (spike/systemid_test.py, spike/systemid.parm, spike/systemid_compare.py, spike/out/systemid_g009/compare.json). Check axis/mode legality, throttle override, SIDD parsing, transfer-function estimate, and whether the 6.8 Hz vs 11.7 Hz comparison is valid. Report findings only: severity, path:line, problem, evidence, smallest fix. If a claim is sound, say so briefly. Read-only; do not edit or run SITL.' > spike/out/audit/hydrogen_7.md 2>&1 &
p3=$!
agy --model=gemini-4-hydrogen-medium --print='You are Hydrogen auditor 4. Read spike/AUDIT-BRIEF.md. Perform a cross-cutting audit of all seven items: SPIKE-REPORT.md, VIO-DESIGN.md, and the uav-simulation skill reference at /home/nnoot/.hermes/profiles/internalos/skills/uav-simulation/references/ardupilot-json-pybullet.md. Look for claims stronger than evidence, contradictions, missing known failures, stale numbers, and unsupported generalization. Report findings only: severity, path:line, problem, evidence, smallest fix. If a claim is sound, say so briefly. Read-only; do not edit or run SITL.' > spike/out/audit/hydrogen_cross.md 2>&1 &
p4=$!

wait "$p1" "$p2" "$p3" "$p4"
echo DONE
wc -c spike/out/audit/hydrogen_*.md
