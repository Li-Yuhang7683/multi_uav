# V1 简化方案 — 母机参考的单从机分阶段相对导航

2026-12-16 用户需求变更。本文件优先于旧 V1_PROJECT_HANDOVER.md 中的通用编队、几何围栏和完整平台路线图。

## 目标

一主一从，任务前明确指定身份。母机作为位置及航向参考，从机按预定阶段进行相对导航，操作者监督并控制阶段推进、停止和接管。室内动捕/室外 RTK 共享相对导航接口仍保留为目标；先验证单一环境，再验证另一环境。通信项目不重复开发。

## 用户明确的流程

1. 从机首先与母机进行相对航向对准。
2. 从机上升，用户提出的相对母机高度为 +2 m。
3. 从机移动到母机参考坐标下的第一个相对目标点。
4. 从机下降到指定高度。
5. 从机移动到最终相对目标点。

+2 m 是用户提出的任务参数，不是已验证的安全间隔。指定高度、相对航向和两个相对目标点均需由操作者明确输入；不推断实际尺寸、接触条件、间隔或安全性。

## 建议的首版行为（尚待用户确认具体操作语义）

- 先仅支持母机稳定保持位置和航向的场景。明确区分母机参考快照与移动母机实时跟随；不自动追逐移动的母机。
- 相对航向定义为与母机航向之差，默认建议 0 表示同向，实际由用户确认。不要将航向对准误解为机头指向母机。
- 相对坐标使用母机水平航向参考的前/左/上米制坐标。不能直接相减不同 PX4 的 LOCAL_NED；共用已验证的任务坐标及参考时刻。母机姿态倾斜不改变任务高度轴。
- 操作者逐阶段确认，未确认不自动进入下一段；母机明显移动、失去有效定位、估计器重置、失去控制权、人工停止或其他异常时不继续自动推进。实际门限及失效策略须独立验证。保留 PX4 原有安全配置、人工接管、原有安全联锁和通信/定位有效性检查；不绕过或降低现有安全限制。
- 首版可使用现有 Python 控制台；WebUI/Rerun 降为后续可选的简洁操作、状态和轨迹展示，不先建设完整平台。

## 不再开发的内容

异型安全包络编辑、地理电子围栏编辑、虚拟交互区域、任意编队/协同轨迹规划、复杂自动避障与通用多机任务平台均不属于本次简化版本。旧几何分支和测试保留，不删除历史功能；不把不开发上层围栏理解为禁用飞控原生围栏或移除已有保护。

## 复用与实施顺序

现有 controller/waypoint_session.py、controller/yaw_waypoint_navigator.py、controller/navigation_session.py、state/coordinate_transform.py、formation/mission_roles.py 与 formation/mission_console.py 是候选复用模块，需逐项审查其接口和实际控制权约束。定位统一基础来自 Phase 3；真实室外局部原点/高程/EKF 接入未验收。不得将离线回归当成真实飞行验证。

A. 明确阶段推进、参考冻结、人工接管和相对坐标定义；只读离线状态机及输入输出测试。
B. 接入现有单机导航接口的模拟适配，验证阶段中断、停止及失败不推进。
C. SITL/无桨地面逐项验证，另行确认实机安全条件、测量误差和气动影响，再决定是否进行分阶段受控飞行。
D. 需要时增加轻量操作界面，不扩大功能范围。

## 版本基准

旧分支 feature/v1-phase4-geometry 保留在 aea3a0d0c933132d42a5723a5f9fc404ffe7809e；CI 49732591986 success，Phase 4.5B 本地验证未收到。不再要求继续该几何开发路线。新分支仅记录需求，本提交未修改任何生产飞控代码或参数，未进行 SITL 或实机试验。

## Step 1 — approved scope and reuse review (2026-12-16)

User accepted the simplified roadmap. Keep stationary leader as the initial scenario and manual stage confirmation, preserving existing safety and takeover mechanisms. The user-specified +2 m remains an unvalidated task input; no real flight settings or trajectories are generated in this step.

Reviewed actual source at 562bb8766713b9f82a807caf3cf84b807892c07b:
- controller/waypoint_session.py: build_route hard-codes old room coordinates and initial center check; run_waypoint_session automatically advances legs and requires Position at entry and observed mode exit. Reuse candidate navigator interfaces, not fixed route or unconditional leg advancement.
- controller/yaw_waypoint_navigator.py: existing fixed WORLD yaw alignment before position navigation, with original state/reset checks; not yet a verified leader-relative heading adapter.
- controller/navigation_session.py: checks initial authorization, airborne state and Position mode; exits on observed Offboard loss. Caller owns connection cleanup; do not reuse as an unreviewed live wrapper.
- state/coordinate_transform.py: explicit calibrated local/world transform math; does not prove common frame validity. Phase 3 outdoor real-source integration still incomplete.
- formation/mission_roles.py: proposed immutable role metadata only; not runtime identity proof.
- formation/separation_monitor.py: current constraint uses actual/predicted horizontal separation, not just 3D distance; height difference does not exempt it. Keep unchanged. No bypass or reduction proposed.
- formation/mission_console.py: existing console is tied to legacy formation lifecycle; reuse concepts after interface review rather than assume drop-in compatibility.

Added formation/relative_sequence.py, an immutable offline rehearsal record with five stage labels, separate confirmation and completion annotations, terminal stop/fault and rejection of wrong or duplicate stage events. It has no target coordinates, telemetry, MAVLink, aircraft mode changes, control authority or live adapters. The annotations are not measured arrival evidence. State records are freely constructible for tests; not a security or safety interlock. Five synthetic tests in the existing whitelist. CI/local acceptance pending. Next step: review input and coordinate contracts and mocked adapter behavior; no real-flight activation without separate validation.

The earlier Phase 4 branch remains unchanged; geometry tests are retained as baseline regressions, but no new geometry work is required. Scope document commit CI 49734972832 succeeded.

## Step 1 closure / Step 2.1 — offline task declaration (2026-12-16)

User WSL transcript at `f6eafb67a7e97e0c0f60ffae40a7b06fab1c511d`: exact SHA, pip check, five sequence tests and 20/20 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 1`. [CI 49736148128](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49736148128) succeeded.

Adds formation/relative_task.py: explicit leader/follower stable IDs, common mission frame label, relative heading in degrees (positive toward left, zero means same heading), declared upper/lower relative heights and two independent horizontal offsets (forward/left, meters). Z is up relative to the declared leader reference, not altitude above ground. Heading range [-180,180] and height ordering are provisional input conventions. No default heights or actual flight settings. Reference validation checks existing localization assignments and enabled profiles, not real physical identity, reference time, or common origin validity. No coordinate transformation, target generator, motion or live adapter. Four synthetic tests. Existing separation and flight safeguards unchanged. CI/local acceptance pending.

## Step 2.1 closure / Step 2.2 — offline coordinate illustration (2026-12-16)

User WSL transcript at `df3be1d6affce46fcd72e6e6ce4feb492b80b37d`: exact SHA, pip check, four task tests and 21/21 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 2.1`. [CI 49737211839](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49737211839) succeeded.

Adds formation/relative_preview.py with synthetic immutable poses, forward/left/up relative coordinates and reversible planar rotation/translation in a common Z-up Cartesian frame. World yaw is +X toward +Y in radians, relative positive yaw is left; reuse wrap_angle. Stage illustrations show nominal endpoints assuming exact arrival at each preceding point and a frozen leader pose. Initial height above declared upper height rejects rather than reversing ascent; equal height is a nominal no-op. Same frame label and explicit identity checked against task and registry declarations, not actual frame alignment, physical identity or time synchronization. Seven synthetic tests cover cardinal and noncardinal coordinate math, stage relationships, heading wrap, height ordering, invalid inputs and overflow. No operational default coordinates, live feedback, execution interface, collision analysis, continuous path, or flight authorization. Existing flight and separation safeguards unchanged. CI/local acceptance pending.

## Step 2.2 closure / Step 2.3 — in-memory rehearsal integration (2026-12-16)

User WSL transcript at `10bcb5e8505056fab7d6ae38e9fa0f2c77d62c87`: exact SHA, pip check, seven coordinate tests and 22/22 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 2.2`. [CI 49738532125](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49738532125) succeeded.

Adds formation/relative_rehearsal.py, combining existing static illustrations and immutable SequenceReview transitions in a single-threaded in-memory rehearsal. Separate confirmation per stage; synthetic ARRIVED advances the review only to the next waiting state, FAILED terminates as fault, MODE_EXIT terminates as stopped. Operator stop works before or during review. Unexpected/duplicate stage events reject. Completed history and terminal reason retained in memory. No callbacks, transport, actual navigator integration, live measurement, timeout or real arrival/takeover evidence. Four synthetic tests exercise normal sequence, rejected events, failure/mode exit at every stage, and stop before/during every stage. Existing flight control and separation checks unchanged. CI/local acceptance pending. Actual navigator adaptation, measured state validation and hardware verification remain open.

## Step 2.3 closure / Step 3.1 — actual navigator manual gate regression (2026-12-16)

User WSL transcript at `feb654bb64882bfe1c47aaef57c96a349bf7570a`: exact SHA, pip check, four rehearsal tests and 23/23 offline entries passed, marker `[PASS] SIMPLE NAVIGATION STEP 2.3`. [CI 49739046693](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49739046693) succeeded.

Reviewed PointNavigator, WaypointNavigator and YawWaypointNavigator actual interfaces. Existing navigate_requested=False permits continued hold streaming after heading alignment; prepare_next_target requires completed previous leg, stable hold and existing interlocks. Added four scenarios to existing scripts/test_yaw_waypoint_session.py using the real controller with the existing synthetic state fixture, ideal tracking and memory-only sender. Check no position movement without navigation request, continued hold after first leg, operator stop and observed Offboard exit at both hold points, zero new packets on abort and no restart. No production controller changes, no new flight values, no modification of safeguards. This does not exercise two-aircraft reference validation, real flight mode handover, actual communication or the complete new relative mission through the navigator. Existing whitelist count remains 23; CI/local acceptance pending.

## Step 3.1 closure / Step 3.2 — offline leader reference review (2026-12-16)

User WSL transcript at `5cae4ecb92216f6ba0642cc3e884d2d194024244`: exact SHA, pip check, four manual gate scenarios, 23/23 offline entries, and marker `[PASS] SIMPLE NAVIGATION STEP 3.1`. [CI 49743755434](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49743755434) succeeded.

Extends OfflineRehearsal with an explicit synthetic reference inspection event. Compares frozen leader identity/frame, displacement and wrapped yaw against caller-provided offline limits; propagates existing diagnostic faults. Faults latch before/during each stage. Four additional tests cover boundaries, heading wrap, fault propagation at every stage, existing stale/reset/invalid flag diagnostics, and invalid policy. No new dependencies or regression entries.

This is not a runtime interlock: inspections are explicitly invoked, diagnostic/pose association and heading freshness remain unverified, and no mandatory real-time inspection or aircraft commands are added. Existing flight safeguards unchanged. No operational threshold defaults. CI/local acceptance pending. Actual dual-aircraft interface and measured feedback remain open.

## Step 3.2 closure / Step 3.3 — full relative rehearsal controller test (2026-12-16)

User WSL transcript at `de422f33d59664bd83e77bb99d63c75a114623a4`: exact SHA, pip check, eight rehearsal tests, 23/23 offline entries and marker `[PASS] SIMPLE NAVIGATION STEP 3.2`. [CI 49744512454](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49744512454) succeeded.

Extends the existing offline XYZ+Yaw test, reusing its actual navigator, state fixture and memory-only sender. Connects synthetic relative preview and manual stage confirmation to controller results, with hold checks between stages and synthetic missing-leader review faults during waiting and navigation. All original target checks remain enabled. No production controller, separation threshold, real aircraft parameter or transport changes. The test-local orchestration is not an installed runtime adapter, real dual-aircraft separation check, dynamic leader tracker, actual arrival evidence or observed hardware takeover. Final rehearsal completion is not manual handover proof. Regression entry count remains 23; local/CI verification pending.

## Step 3 closure — offline baseline review (2026-12-16)

User WSL transcript at `25d2770950c622aa459358a794bf4bc903adf474`: exact SHA, pip check, all three relative rehearsal/controller scenarios (ALL_FIVE_STAGES, WAITING, MOVING), 23/23 offline entries and marker `[PASS] SIMPLE NAVIGATION STEP 3.3`. [CI 49745030852](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49745030852) succeeded.

Reviewed the four relative modules and controller integration test at this exact baseline. Comparison against the previous geometry baseline aea3a0d0c933132d42a5723a5f9fc404ffe7809e contains twelve changed files: four offline relative modules, four corresponding test files, two documents, whitelist runner and existing XYZ+Yaw test. No existing production controller or safety module changes. The 23-entry whitelist includes 19 unittest files (124 test methods) and four script entries.

Acceptance is limited to offline declaration, coordinate arithmetic, manual sequence rehearsal, synthetic reference fault events and ideal-feedback controller integration. No new geometry features are required.

Remaining implementation/verification gates:
- Static stage endpoints assume frozen leader and exact previous arrival; actual starting state and common frame/time/heading evidence are not established. Current preview rejects initial height above requested ascent endpoint; it does not implement a live alternate behavior.
- OfflineRehearsal uses explicit inspection events and synthetic completion annotations. The diagnostic report alone does not bind to the supplied pose or establish heading freshness, physical identity or reference provenance. Caller-supplied review limits are not approved flight limits.
- The complete sequence/controller orchestration exists only in a test function; no standalone relative mission runtime, actual dual-aircraft feedback, measured separation enforcement, command ownership, or verified hardware mode handover exists for the new flow. Ideal feedback does not establish tracking performance.
- The retained navigator checks bounds and existing safeguards; existing separation policy is not replaced by the new reference review. Do not treat height difference or manual supervision as permission to bypass protection. No actual aircraft flight parameters have been selected.
- Outdoor actual EKF origin, heading conversion and altitude datum verification remain open.

Next stage is Step 4: first a bounded simulation-only operating entry point and acceptance of the operator interaction; then dual-instance SITL and read-only/no-prop ground feedback checks before separate hardware safety review. Keep the one-leader/one-follower five-stage scope. No broad platform, new geometry types or real-flight activation in this closure.

This document-only closure changes no executable code. Code acceptance baseline remains the SHA above. Closure commit CI is separate; no new local code regression is required solely for this documentation update.

## Step 4.1 — standalone synthetic console (2026-12-16)

Document-only Step 3 closure at 40feda295904a33fc9b3e2a65676ddb521ab9f4d passed [CI 49745641448](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49745641448).

Run from repository root with `python -m scripts.relative_simulation`. Commands: next (one synthetic stage), status, fault (synthetic missing leader), stop, quit. EOF and exceptions stop the memory sender. The fixed regression fixture is not measured aircraft geometry or a flight parameter recommendation. No transport, hardware, external profile/target options or SITL connections. Virtual time only; each confirmed stage is bounded to 600 updates plus 20 hold updates. Between commands the simulation clock pauses, so this console is not a real-time hold controller. Existing navigator and target checks are reused with ideal feedback. The explicit fault command runs between stages, not asynchronously during a stage; Step 3.3 still covers in-motion fault injection. Completion and stop close the memory sender, not actual PX4 handover. No change to production controller or safety code. Five CLI tests added to offline whitelist (24 entries). CI/local acceptance pending.

## Step 4.3 — revised hardware test configuration (2026-12-17)

Operator elected to skip dual-instance SITL. Step 4.1 code baseline `375ca80b35e38eb28528bcb72ac101d1a905e5bf` passed 24/24 local offline entries and [CI 49746006402](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49746006402). Ground verification precedes any new flight execution.

Operator-declared current pair: leader body_5 at 192.168.31.42, follower body_4 at 192.168.31.28. Updated only the aircraft IP fields in config/vehicles.json. Existing system/component IDs, UDP ports, ground address and transforms are retained, not newly verified. Roles are recorded here as the current test assignment, not a runtime role binding. Do not infer identity from name/IP; verify actual aircraft feedback and common reference before further tests. Legacy flight and diagnostic scripts may hard-code older endpoints/roles; do not use them as the new mission entry point. No controller, legacy flight-script, protection or calibration changes.

## Step 4.4.1 — ground feedback entry point (2026-12-17)

Operator reports both SYS_IDs match configuration, external vision position/height/yaw fusion and local state validity on both PX4 1.18.0 aircraft, and confirms common coordinates/heading by physical placement. heading_good_for_control was False in NSH logs; operator states it does not affect the current local setup. Treat this as operator evidence for ground review, not a waiver of any existing flight check. Manual control signal lost was reported and remains a flight verification item. No further SITL requested.

New entry point: `python -m scripts.relative_ground_preview --leader body_5 --follower body_4`. Explicit pair from current config; no hardcoded endpoints. Disarmed on-ground fresh flight feedback, existing SafetyMonitor and world-transform/reset checks, fresh position and yaw and bounded receive-time skew required for snapshot. No control sender, arming or mode command. GCS heartbeat and telemetry interval requests only. Bounded 20 s acquisition; optional explicit seven-number static illustration, not a flight plan or clearance test. Receive-time skew is not sensor synchronization. No hardware validation yet. Four synthetic tests, 25 whitelist entries; CI/local acceptance pending.
