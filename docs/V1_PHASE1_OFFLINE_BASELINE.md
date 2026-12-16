# V1 Phase 1 — offline baseline (in progress)

Baseline main: `da3f5d7f5a7268a2094b1c70879674c696b6c552`. No production behavior or flight thresholds changed in this step.

## Test classification

Only the following five entry points are selected by the offline runner. The historical scripts use synthetic state and fake senders; the console tests mock input. The runner launches each in a fresh Python process and rejects socket operations and common process-spawning operations via a Python audit hook. This is defense in depth for trusted tests, not a general sandbox.

| Category | Entry points |
| --- | --- |
| Offline allowlist | tests/test_mission_console.py; scripts/test_point_navigator.py; scripts/test_waypoint_session.py; scripts/test_yaw_waypoint_session.py; scripts/test_feedback_hold.py |
| Network diagnostics, not offline | scripts/test_body_4.py; scripts/test_body_4_new_link.py; scripts/test_body_4_stability.py; scripts/test_body_5.py; scripts/test_dual_uav.py; test_udp_clients.py |
| Live feedback / shadow, not offline | scripts/test_body_4_safety.py; scripts/test_body_4_shadow.py |
| Bench or control transmission, not offline | scripts/test_body_4_offboard_bench.py; scripts/test_body_4_offboard_loss.py; test_ground_setpoint.py |
| Simulation with MAVLink network/control, not offline | scripts/test_sitl_offboard.py |

No broad unittest/pytest discovery at the repository root. All other scripts are excluded by default.

## Reproduction

From repository root in the existing multi-uav environment (historically Python 3.10.12):
```bash
python --version
python -m pip check
python scripts/run_offline_regression.py
```

Single test reproduction:
```bash
python -I -B scripts/run_offline_regression.py --case scripts/test_feedback_hold.py
```

## Known discrepancy (static evidence, execution pending)

SafetyConfig.position_timeout_ms = 3000.0; feedback_hold.MAX_HOLD_AGE_MS = 3000.0. DataTimestamp.is_fresh accepts ages through the configured threshold. The legacy feedback-hold script assumes stale detection at 150 ms and a deadline at 300 ms. Thus the initial sample at 150 ms is not stale under the current default; the script is expected to fail its replay assertion rather than exercise its intended recovery branch.

There is also no positive interval between the default stale threshold and the absolute hold deadline measured from last feedback. The intended semantics require separate review; changing historical expectations alone is not evidence of correctness. Do not widen thresholds or claim flight readiness to make this test pass. The runner deliberately reports failures and exits nonzero.

## Acceptance status

- Source baseline and test entry classification: recorded.
- Actual baseline run and CI evidence: pending.
- Feedback hold semantics and repair: pending.
- SITL and hardware: not performed by this step.
- No authorization for live operations is implied.
