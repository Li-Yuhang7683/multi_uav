"""Full XYZ + Yaw waypoint integration test. No real UDP."""

import io
import math

from contextlib import redirect_stdout
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

from state.vehicle_state import (
    Vector3,
    VehicleState,
    DataTimestamp,
    LocalKinematicState,
    WorldKinematicState,
    FlightState,
    EstimatorState,
    ResetState,
    AttitudeState,
    EulerAngles,
)

from state.coordinate_transform import CoordinateTransform

from state.yaw_state import (
    yaw_error,
    world_to_local_yaw,
    read_yaw_feedback,
)

from safety.target_guard import FlightBounds, TargetGuard

from controller.offboard_state_machine import OffboardPhase
from controller.yaw_waypoint_navigator import YawWaypointNavigator

import controller.waypoint_session as session


START = Vector3(-0.30, -0.75, 0.78)
ZERO = Vector3(0.0, 0.0, 0.0)

HEIGHT = 0.80
STEP_NS = 50_000_000

transform = CoordinateTransform(
    local_x_yaw_rad=0.0,
    translation=ZERO,
)

guard = TargetGuard(
    FlightBounds(
        minimum=Vector3(-1.03, -1.48, 0.10),
        maximum=Vector3(0.43, -0.03, 1.30),
        margin_m=0.05,
        world_frame="WORLD_FLU",
    )
)


def make_state(
    now_ns,
    position,
    velocity,
    local_yaw,
    local_rate,
    reset=10,
    stale_yaw=False,
):

    ts = DataTimestamp(receive_time_ns=now_ns)

    yaw_ts = DataTimestamp(
        receive_time_ns=(
            now_ns - 3_001_000_000
            if stale_yaw else now_ns
        )
    )

    state = VehicleState(
        name="body_4",
        sys_id=4,
        comp_id=1,
    )

    state.local = LocalKinematicState(
        position=transform.world_to_local_position(position),
        velocity=Vector3(
            velocity.x,
            -velocity.y,
            -velocity.z,
        ),
        timestamp=ts,
    )

    state.world = WorldKinematicState(
        position=position,
        velocity=velocity,
        frame="WORLD_FLU",
        transform_valid=True,
        timestamp=ts,
    )

    state.flight = FlightState(
        armed=True,
        heartbeat_timestamp=ts,
        landed_timestamp=ts,
    )

    state.estimator = EstimatorState(
        horizontal_position_valid=True,
        vertical_position_valid=True,
        horizontal_velocity_valid=True,
        vertical_velocity_valid=True,
        attitude_valid=True,
        timestamp=ts,
    )

    state.reset = ResetState(
        odometry_reset_counter=reset,
        timestamp=ts,
    )

    state.attitude = AttitudeState(
        euler=EulerAngles(
            roll=0.0,
            pitch=0.0,
            yaw=local_yaw,
        ),
        angular_velocity=Vector3(
            0.0, 0.0, local_rate
        ),
        euler_timestamp=yaw_ts,
        angular_velocity_timestamp=yaw_ts,
    )

    return state


def feedback(offboard=False):

    return SimpleNamespace(
        heartbeat_fresh=True,
        landed_state_fresh=True,
        armed=True,
        airborne=True,
        offboard=offboard,
        main_mode=6 if offboard else 3,
        mode_name="OFFBOARD" if offboard else "POSCTL",
    )


def run_case(start_deg, target_deg, fault=None):

    now_ns = 1_000_000_000

    position = START
    last_position_ref = START

    local_yaw = world_to_local_yaw(
        transform, math.radians(start_deg)
    )

    initial_local_yaw = local_yaw
    last_yaw_ref = local_yaw

    target_world_yaw = math.radians(target_deg)

    target_local_yaw = world_to_local_yaw(
        transform, target_world_yaw
    )

    packets = []
    offboard = False
    offboard_entries = 0

    cutoff_count = None
    injected = False

    route = session.build_route(
        START,
        guard,
        cruise_height=HEIGHT,
    )

    def sender(x, y, z, *, yaw):

        nonlocal last_position_ref
        nonlocal last_yaw_ref

        world = transform.local_to_world_position(
            Vector3(x, y, z)
        )

        assert guard.check_target(
            world,
            frame="WORLD_FLU",
        ).accepted

        # Position must remain unchanged during alignment.
        if not nav.yaw_aligned:
            assert world == START

        # Keep the initial heading during prestream.
        if nav.fsm.phase in (
            OffboardPhase.PRESTREAM,
            OffboardPhase.WAIT_OFFBOARD,
        ):
            assert abs(
                yaw_error(yaw, initial_local_yaw)
            ) < 1e-8

        # After alignment, every packet must use target yaw.
        if nav.yaw_aligned:
            assert abs(
                yaw_error(yaw, target_local_yaw)
            ) < 1e-8

        last_position_ref = world
        last_yaw_ref = yaw

        packets.append(
            (now_ns, world, yaw, nav.yaw_aligned)
        )

        return True

    nav = YawWaypointNavigator(
        vehicle_name="body_4",
        transform=transform,
        target_guard=guard,
        sender=sender,
        target_yaw_rad=target_world_yaw,
    )

    original_streamer = nav.streamer

    def poll_state():

        nonlocal now_ns
        nonlocal position
        nonlocal local_yaw
        nonlocal offboard
        nonlocal offboard_entries
        nonlocal cutoff_count
        nonlocal injected

        now_ns += STEP_NS

        dt = STEP_NS / 1e9

        previous_position = position
        previous_yaw = local_yaw

        # Ideal tracking of the preceding reference.
        position = last_position_ref
        local_yaw = last_yaw_ref

        velocity = Vector3(
            (position.x - previous_position.x) / dt,
            (position.y - previous_position.y) / dt,
            (position.z - previous_position.z) / dt,
        )

        phase = nav.fsm.phase

        if (
            phase == OffboardPhase.WAIT_OFFBOARD
            and not offboard
        ):
            offboard = True
            offboard_entries += 1

        reset = 10
        stale_yaw = False

        # Inject faults once position navigation begins.
        if (
            fault is not None
            and phase == OffboardPhase.NAVIGATING
            and not injected
        ):

            injected = True
            cutoff_count = len(packets)

            if fault == "MODE_EXIT":
                offboard = False

            elif fault == "RESET":
                reset = 11

            elif fault == "STALE_YAW":
                stale_yaw = True

            elif fault == "YAW_TRACKING":
                local_yaw += math.radians(20)

        local_rate = (
            yaw_error(local_yaw, previous_yaw) / dt
        )

        # Final manual takeover after completing return to A.
        if (
            fault is None
            and nav.completed
            and nav.target == START
        ):
            cutoff_count = len(packets)
            offboard = False

        state = make_state(
            now_ns,
            position,
            velocity,
            local_yaw,
            local_rate,
            reset=reset,
            stale_yaw=stale_yaw,
        )

        return state, feedback(offboard), now_ns

    fake_clock = SimpleNamespace(
        monotonic=lambda: now_ns / 1e9,
        sleep=lambda _: None,
    )

    authorization = SimpleNamespace(
        authorized=True,
        reasons=(),
    )

    output = io.StringIO()

    result = None
    error = None

    try:

        with redirect_stdout(output):

            with patch.object(session, "time", fake_clock):

                result = session.run_waypoint_session(
                    navigator=nav,
                    state=make_state(
                        now_ns,
                        START,
                        ZERO,
                        local_yaw,
                        0.0,
                    ),
                    feedback=feedback(False),
                    now_ns=now_ns,
                    authorization=authorization,
                    poll_state=poll_state,
                    cruise_height=HEIGHT,
                )

    except RuntimeError as exc:

        error = str(exc)

    log = output.getvalue()

    assert nav.streamer is original_streamer
    assert not nav.streamer.running
    assert offboard_entries == 1

    assert cutoff_count is not None
    assert len(packets) == cutoff_count

    if fault is None:

        assert error is None, error
        assert result == "COMPLETED", log

        assert nav.yaw_aligned

        # Verify yaw completion occurs before position movement.
        yaw_index = log.index("[PASS] Target yaw reached")
        nav_index = log.index("[PHASE] NAVIGATING")

        assert yaw_index < nav_index

        print("[PASS] Initial yaw alignment completed")

        # Verify ordered waypoint completion.
        cursor = 0

        for label in ("P1", "P2", "P3", "P4", "A"):

            marker = f"[PASS] Waypoint {label} reached"

            index = log.find(marker, cursor)

            assert index >= 0, marker

            cursor = index + len(marker)

            print(marker)

        # Each commanded waypoint must appear in order.
        cursor = 0

        for point in route:

            while (
                cursor < len(packets)
                and packets[cursor][1] != point
            ):
                cursor += 1

            assert cursor < len(packets), point

            cursor += 1

        assert all(p.z == HEIGHT for p in route[:4])
        assert route[-1] == START

        assert packets[-1][1] == START

        assert abs(
            yaw_error(
                packets[-1][2],
                target_local_yaw,
            )
        ) < 1e-8

        gaps = [
            (b[0] - a[0]) / 1e6
            for a, b in zip(packets, packets[1:])
        ]

        assert max(gaps) <= 50.001

        max_yaw_rate = max(
            abs(math.degrees(
                yaw_error(b[2], a[2])
            )) / (STEP_NS / 1e9)
            for a, b in zip(packets, packets[1:])
        )

        assert max_yaw_rate <= 30.000001

        print("[PASS] Custom cruise height maintained in targets")
        print("[PASS] Fixed yaw maintained throughout navigation")
        print("[PASS] Returned to initial XYZ")
        print("[PASS] Single Offboard session")
        print("[PASS] Continuous combined setpoint stream")

        print("Sent targets:", len(packets))
        print(f"Maximum send gap: {max(gaps):.3f} ms")
        print(f"Maximum yaw reference rate: {max_yaw_rate:.3f} deg/s")
        print(f"Simulated duration: {(now_ns-1e9)/1e9:.2f} s")

        print("[PASS] Final Position handover")

    elif fault == "MODE_EXIT":

        assert injected
        assert error is None, error
        assert result == "MODE_EXIT"

        print("[PASS] Early manual takeover")

    else:

        expected = {
            "RESET": "ESTIMATOR_RESET",
            "STALE_YAW": "YAW_STALE",
            "YAW_TRACKING": "YAW_TRACKING_ERROR",
        }[fault]

        assert injected
        assert error is not None
        assert expected in error, error

        print(f"[PASS] {expected} abort")
        print("[PASS] No target sent after abort")


def test_yaw_freshness_boundary():
    now = 10_000_000_000
    state = make_state(now, START, ZERO, 0.0, 0.0)
    for age in (101, 2999, 3000):
        state.attitude = replace(
            state.attitude,
            euler_timestamp=DataTimestamp(receive_time_ns=now - age * 1_000_000),
        )
        assert read_yaw_feedback(state, transform, now_ns=now).age_ms == age
    for age in (3001, -1):
        state.attitude = replace(
            state.attitude,
            euler_timestamp=DataTimestamp(receive_time_ns=now - age * 1_000_000),
        )
        try:
            read_yaw_feedback(state, transform, now_ns=now)
        except RuntimeError as exc:
            assert str(exc) == "YAW_STALE"
        else:
            raise AssertionError("Invalid yaw timestamp accepted")
    print("[PASS] Actual default yaw freshness boundary")


def test_manual_stage_gate_and_takeover(*, after_arrival, mode_exit):
    """Exercise actual navigator with an in-memory sender and ideal feedback.

    No two-aircraft movement, real telemetry, transport or flight authority.
    """
    now = 1_000_000_000
    target = session.build_route(START, guard, cruise_height=HEIGHT)[0]
    position, local_yaw = START, 0.0
    last_position, last_yaw = position, local_yaw
    packets = []
    offboard = False

    def sender(x, y, z, *, yaw):
        nonlocal last_position, last_yaw
        last_position = transform.local_to_world_position(Vector3(x, y, z))
        last_yaw = yaw
        assert guard.check_target(last_position, frame="WORLD_FLU").accepted
        packets.append((last_position, yaw))
        return True

    nav = YawWaypointNavigator(
        vehicle_name="body_4",
        transform=transform,
        target_guard=guard,
        sender=sender,
        target_yaw_rad=math.radians(90),
    )

    def tick(*, navigate=False, stop=False, exit_mode=False):
        nonlocal now, position, local_yaw, offboard
        now += STEP_NS
        dt = STEP_NS / 1e9
        previous_position, previous_yaw = position, local_yaw
        position, local_yaw = last_position, last_yaw
        velocity = Vector3(*((p-q)/dt for p,q in
            zip(position.as_tuple(),previous_position.as_tuple())))
        rate = yaw_error(local_yaw, previous_yaw) / dt
        if nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD:
            offboard = True
        if exit_mode:
            offboard = False
        return nav.update(
            make_state(now,position,velocity,local_yaw,rate),
            flight_authorized=True,airborne=True,offboard=offboard,
            navigate_requested=navigate,stop_requested=stop,now_ns=now,
        )

    nav.start(make_state(now,START,ZERO,local_yaw,0.0),target,
              flight_authorized=True,airborne=True,offboard=False,now_ns=now)
    try:
        for _ in range(600):
            result = tick()
            assert result.phase is not OffboardPhase.ABORTED, result.reason
            if nav.yaw_aligned and result.phase is OffboardPhase.HOLD:
                break
        else:
            raise AssertionError("Synthetic heading alignment did not finish")

        count = len(packets)
        for _ in range(20):
            result = tick()
            assert result.phase is OffboardPhase.HOLD
            assert not result.completed
        assert len(packets) > count
        assert all(p == START for p,_ in packets)

        if after_arrival:
            for _ in range(600):
                result = tick(navigate=True)
                assert result.phase is not OffboardPhase.ABORTED, result.reason
                if result.completed:
                    break
            else:
                raise AssertionError("Synthetic first leg did not finish")
            count = len(packets)
            for _ in range(20):
                result = tick()
                assert result.phase is OffboardPhase.HOLD
                assert result.completed
            assert len(packets) > count
            assert all(p == target for p,_ in packets[count:])

        count = len(packets)
        result = tick(stop=not mode_exit,exit_mode=mode_exit)
        assert result.phase is OffboardPhase.ABORTED
        assert result.reason == ("OFFBOARD_MODE_LOST" if mode_exit else "OPERATOR_STOP")
        assert not nav.streamer.running
        assert len(packets) == count
        # Even a later synthetic navigation request cannot restart it.
        result = tick(navigate=True)
        assert result.phase is OffboardPhase.ABORTED
        assert len(packets) == count
    finally:
        nav.streamer.stop()

    print("[PASS] Manual stage gate and terminal stream stop:",
          "after arrival" if after_arrival else "after alignment",
          "mode exit" if mode_exit else "operator stop")


def test_relative_rehearsal_controller(fault_phase=None):
    """Connect actual controller to the relative rehearsal in memory only.

    All coordinates, state, arrival and reference evidence are synthetic.
    This test is not a live mission adapter or authorization.
    """
    from formation.relative_task import RelativeTask, HorizontalOffset
    from formation.relative_preview import IllustrativePose, illustrate
    from formation.relative_rehearsal import OfflineRehearsal, MockOutcome
    from formation.relative_sequence import Stage, STAGES, ReviewStatus
    from localization.models import MissionFrame, LocalizationAssignment
    from localization.configuration import LocalizationCatalog
    from localization.diagnostics import DiagnosticReport
    from vehicles.profiles import VehicleProfile, VehicleRegistry

    registry = VehicleRegistry((
        VehicleProfile("id-1","synthetic-leader",1,1,"192.0.2.1",14550,15001,True,"sitl"),
        VehicleProfile("id-2","body_4",4,1,"192.0.2.2",14550,15002,True,"sitl"),
    ),source_system_id=245)
    catalog = LocalizationCatalog(
        (MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE"),),
        (LocalizationAssignment("id-1","site"),LocalizationAssignment("id-2","site")))
    leader = IllustrativePose("id-1","site",Vector3(-.30,-1.35,.45),math.pi/2)
    follower = IllustrativePose("id-2","site",START,0)
    task = RelativeTask("id-1","id-2","site",0,.5,
                        HorizontalOffset(.6,.35),.2,HorizontalOffset(.75,.15))
    preview = illustrate(task,leader,follower,catalog,registry)
    rehearsal = OfflineRehearsal(task,leader,follower,catalog,registry)
    report = DiagnosticReport("NO_ANOMALY_UNVERIFIED",(),0)

    now = 1_000_000_000
    position, local_yaw = START, 0.0
    last_position, last_yaw = position, local_yaw
    packets = []
    offboard = False
    state = make_state(now,START,ZERO,local_yaw,0.0)

    def sender(x,y,z,*,yaw):
        nonlocal last_position,last_yaw
        last_position = transform.local_to_world_position(Vector3(x,y,z))
        last_yaw = yaw
        assert guard.check_target(last_position,frame="WORLD_FLU").accepted
        packets.append((last_position,yaw))
        return True

    nav = YawWaypointNavigator(
        vehicle_name="body_4",transform=transform,target_guard=guard,
        sender=sender,target_yaw_rad=preview[0].world_yaw_rad)

    def tick(*,navigate=False,reference_fault=False):
        nonlocal now,position,local_yaw,offboard,state
        now += STEP_NS
        dt = STEP_NS / 1e9
        previous_position,previous_yaw = position,local_yaw
        position,local_yaw = last_position,last_yaw
        velocity = Vector3(*((p-q)/dt for p,q in
            zip(position.as_tuple(),previous_position.as_tuple())))
        rate = yaw_error(local_yaw,previous_yaw)/dt
        state = make_state(now,position,velocity,local_yaw,rate)
        if nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD:
            offboard = True
        # Explicit review event, not actual telemetry or a flight threshold.
        rehearsal.inspect_leader(None if reference_fault else leader,report,
                                 position_limit_m=.25,yaw_limit_rad=.25)
        return nav.update(state,flight_authorized=True,airborne=True,
                          offboard=offboard,navigate_requested=navigate and not rehearsal.review.terminal,
                          stop_requested=rehearsal.review.terminal,now_ns=now)

    def assert_terminal_stop():
        count = len(packets)
        result = tick(reference_fault=True)
        assert rehearsal.review.status is ReviewStatus.FAULT
        assert rehearsal.termination == "REFERENCE_POSE_MISSING_OR_INVALID"
        assert result.phase is OffboardPhase.ABORTED
        assert not nav.streamer.running
        assert len(packets) == count
        tick(navigate=True)
        assert len(packets) == count

    def wait_at(point):
        count = len(packets)
        for _ in range(20):
            result = tick()
            assert result.phase is OffboardPhase.HOLD, result.reason
        assert len(packets) > count
        assert all(math.dist(p.as_tuple(),point.as_tuple()) < 1e-9
                   for p,_ in packets[count:])

    try:
        rehearsal.confirm(Stage.ALIGN_YAW)
        nav.start(state,preview[1].world_position_m,
                  flight_authorized=True,airborne=True,offboard=False,now_ns=now)
        for _ in range(600):
            result = tick()
            assert result.phase is not OffboardPhase.ABORTED, result.reason
            if nav.yaw_aligned and result.phase is OffboardPhase.HOLD:
                break
        else:
            raise AssertionError("Synthetic alignment timeout")
        assert all(p == START for p,_ in packets)
        rehearsal.record_mock_outcome(Stage.ALIGN_YAW,MockOutcome.ARRIVED)
        wait_at(START)
        if fault_phase == "WAITING":
            assert_terminal_stop()
            assert rehearsal.completed == (Stage.ALIGN_YAW,)
            return

        for index,stage in enumerate(STAGES[1:],1):
            record = rehearsal.confirm(stage)
            assert record == preview[index]
            if index > 1:
                assert nav.prepare_next_target(
                    state,record.world_position_m,flight_authorized=True,
                    airborne=True,offboard=True,now_ns=now)
            for _ in range(600):
                result = tick(navigate=True)
                assert result.phase is not OffboardPhase.ABORTED, result.reason
                if fault_phase == "MOVING" and stage is Stage.TRANSIT and result.phase is OffboardPhase.NAVIGATING:
                    assert_terminal_stop()
                    assert rehearsal.completed == STAGES[:index]
                    return
                if result.completed:
                    assert result.phase is OffboardPhase.HOLD
                    break
            else:
                raise AssertionError("Synthetic arrival timeout")
            assert math.dist(position.as_tuple(),record.world_position_m.as_tuple()) < 1e-9
            # Final completion is a rehearsal result only, not RC handover.
            rehearsal.record_mock_outcome(stage,MockOutcome.ARRIVED)
            if stage is not STAGES[-1]:
                wait_at(record.world_position_m)
        assert fault_phase is None
        assert rehearsal.completed == STAGES
        assert rehearsal.review.status is ReviewStatus.REHEARSAL_COMPLETE
        assert all(guard.check_target(p,frame="WORLD_FLU").accepted for p,_ in packets)
    finally:
        nav.streamer.stop()


test_yaw_freshness_boundary()

print("========== NORMAL XYZ + YAW TEST ==========")
run_case(0, 90)

print("\n========== YAW WRAP TEST ==========")
run_case(170, -170)

print("\n========== EARLY HANDOVER TEST ==========")
run_case(0, 90, "MODE_EXIT")

print("\n========== ESTIMATOR RESET TEST ==========")
run_case(0, 90, "RESET")

print("\n========== STALE YAW TEST ==========")
run_case(0, 90, "STALE_YAW")

print("\n========== YAW TRACKING ERROR TEST ==========")
run_case(0, 90, "YAW_TRACKING")

print("\n========== MANUAL STAGE GATE TEST ==========")
for after_arrival in (False,True):
    for mode_exit in (False,True):
        test_manual_stage_gate_and_takeover(after_arrival=after_arrival,mode_exit=mode_exit)

print("\n========== RELATIVE REHEARSAL CONTROLLER TEST ==========")
for fault_phase in (None,"WAITING","MOVING"):
    test_relative_rehearsal_controller(fault_phase)
    print("[PASS] Relative rehearsal controller:",fault_phase or "ALL_FIVE_STAGES")

print("\n[PASS] All XYZ + Yaw mission integration tests passed")
print("Real UDP packets: 0")
