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

## Known discrepancy (reproduced in CI)

SafetyConfig.position_timeout_ms = 3000.0; feedback_hold.MAX_HOLD_AGE_MS = 3000.0. DataTimestamp.is_fresh accepts ages through the configured threshold. The legacy feedback-hold script assumes stale detection at 150 ms and a deadline at 300 ms. Thus the initial sample at 150 ms is not stale under the current default; the script failed its replay assertion rather than exercising its intended recovery branch (see evidence below).

There is also no positive interval between the default stale threshold and the absolute hold deadline measured from last feedback. The intended semantics require separate review; changing historical expectations alone is not evidence of correctness. Do not widen thresholds or claim flight readiness to make this test pass. The runner deliberately reports failures and exits nonzero.

## Acceptance status

- Source baseline and test entry classification: recorded.
- Actual baseline run and CI evidence: executed; 3/5 entry points passed, 2/5 failed.
- Feedback hold and stale-yaw semantics and repair: pending. Phase 1 is not complete.
- SITL and hardware: not performed by this step.
- No authorization for live operations is implied.

## Recorded CI evidence (2026-12-16)

- [Run 49708136211](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49708136211), commit `e5866570634f5280444d42792a06f455378136a9`: setup-python failed because ubuntu-latest resolved to Ubuntu 26.04 and did not provide Python 3.10.12; no test ran.
- [Run 49708186878](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49708186878), commit `1e6003be4459d39c56b9196be59b0cf2250c5ad5`, job 153121906835: Ubuntu 22.04, Python 3.10.12; all three pinned dependencies installed, pip check passed. The offline runner finished with exit 1.

| Entry point | Observed result |
| --- | --- |
| tests/test_mission_console.py | PASS (2 unittest cases) |
| scripts/test_point_navigator.py | PASS |
| scripts/test_waypoint_session.py | PASS |
| scripts/test_yaw_waypoint_session.py | FAIL: STALE_YAW, line 370, assert len(packets) == cutoff_count |
| scripts/test_feedback_hold.py | FAIL: RECOVERY, line 313, assert replayed |

The yaw script creates an attitude timestamp aged 101 ms for STALE_YAW, while state/yaw_state.py defaults to 3000 ms. This is a second policy/test mismatch; the CI trace establishes the failed packet-count assertion, not a hardware hazard measurement. The first failing assertion terminates each script: later cases in those scripts have not been verified. No audit-hook rejection was observed in this run. The runner is not a general security sandbox.

## Next single task

Define and test consistent position/yaw freshness, bounded hold deadline, and explicit failure semantics, without treating historical timing values as flight-approved. First isolate the existing failures and add boundary tests; preserve current production behavior until the intended policy is explicit. Do not begin Phase 2 until Phase 1 has a defensible passing offline baseline. Current user's WSL working tree and environment have not been independently inspected in this session; the CI environment is separate.

Repository metadata returned public visibility, contrary to the historical migration record's Private designation. No visibility setting changed. Review the repository's publication authorization separately; no new actual vehicle configuration or logs were committed in this step.

## Phase 1.2 candidate

Preserve the production 3000 ms position and yaw freshness defaults and the 3000 ms maximum absolute hold age. In the default policy stale feedback has no replay interval, so the helper fails closed. The historical 100/300 ms timings are now explicit synthetic test inputs, not a proposed flight configuration. The yaw fault injection uses 3001 ms to test the actual default, with separate 101/2999/3000/3001 ms and future-timestamp checks. The helper stops the streamer on exceptions and observed manual takeover. No vehicle configuration, formation algorithm or flight authorization changed. The initial candidate was superseded by the immutable-snapshot test fix. The original 3/5 baseline remains recorded above; see actual new CI evidence below.

### Phase 1.2 validation evidence (2026-12-16)

- [Run 49709234539](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49709234539), commit `dccf598ca2e2ff46209f2460036fbf1e069b1645`: 4/5 entry points passed. Feedback hold passed; the new yaw boundary test incorrectly assigned a frozen AttitudeState field (FrozenInstanceError).
- [Run 49709275425](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49709275425), commit `ca35367e500d88f31b4ee739a51c00fa9048f345`, job 153125516547: success, 5/5 entry points passed. The corrected test uses dataclasses.replace. All five historical hold cases and new default/invalid-limit boundary checks passed. All six historical yaw mission cases and the new yaw freshness boundary passed. All three other offline entry points passed. No audit-hook rejection observed.

The cloud offline gate is green for this tested code SHA. Production timing defaults are unchanged, and the synthetic hold window is not enabled in the real vehicle entry points. Stopping the software sender is not proof of PX4 failsafe/Position takeover. The 3000 ms normal freshness policy remains an engineering and flight acceptance risk, not a V1 flight-approved value.

### Remaining Phase 1 gate

Confirm the user's existing WSL repository is clean, fetch this development branch, check Python/dependencies, and execute the explicit offline runner in the user's existing environment. No ROS 2, ESP32 changes, SITL or real vehicle network required. Do not merge or enter Phase 2 on the basis of cloud results alone if local environment verification is outstanding. No whole-repository line-by-line audit, SITL or hardware acceptance claimed.

### Phase 1 closure (2026-12-16)

User supplied local WSL terminal output at `fa4ada1965ab8bca37000c72c01a56a598b7b6c2`: clean initial worktree check and exact SHA check passed, Python 3.10.12, pip check reported no broken requirements, all five explicit offline entries passed, and final marker `[PASS] PHASE 1 LOCAL OFFLINE VERIFICATION`. The latest documentation-only commit also passed [CI 49709385806](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49709385806). Local evidence is user-reported terminal output, not a remote login.

Phase 1 offline gate: PASS. Next: Phase 2 vehicle profiles and role binding. Retain the historical freshness-policy risk and all pending SITL/hardware gates. No flight authorization implied.
