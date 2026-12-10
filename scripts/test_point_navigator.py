"""
单机导航控制器离线集成测试。

没有真实 Socket，没有 MAVLink 网络发送。
模拟飞机理想跟踪参考轨迹。
"""

import math

from state.vehicle_state import (
    Vector3,
    VehicleState,
    DataTimestamp,
    LocalKinematicState,
    WorldKinematicState,
    FlightState,
    EstimatorState,
    ResetState,
)

from state.coordinate_transform import CoordinateTransform

from safety.target_guard import FlightBounds, TargetGuard

from controller.point_navigator import PointNavigator

from controller.offboard_state_machine import OffboardPhase


P = OffboardPhase

START = Vector3(1.6, -1.7, 0.4)
TARGET = Vector3(2.1, -1.2, 0.6)
ZERO = Vector3(0.0, 0.0, 0.0)

BASE_NS = 1_000_000_000
STEP_NS = 50_000_000

transform = CoordinateTransform(
    local_x_yaw_rad=0.0,
    translation=ZERO,
)

# 仅用于离线测试
bounds = FlightBounds(
    minimum=Vector3(-3.0, -3.0, 0.0),
    maximum=Vector3(3.0, 3.0, 2.5),
    margin_m=0.2,
)

guard = TargetGuard(bounds)


class FakeSender:

    def __init__(self):
        self.targets = []
        self.success = True

    def __call__(self, x, y, z):

        if not self.success:
            return False

        self.targets.append(Vector3(x, y, z))

        return True


def make_state(
    now_ns,
    position=START,
    velocity=ZERO,
    reset_counter=181,
    armed=True,
    valid=True,
):

    timestamp = DataTimestamp(
        receive_time_ns=now_ns,
    )

    state = VehicleState(
        name="body_4",
        sys_id=4,
        comp_id=1,
    )

    state.local = LocalKinematicState(
        position=transform.world_to_local_position(
            position
        ),
        velocity=Vector3(
            velocity.x,
            -velocity.y,
            -velocity.z,
        ),
        timestamp=timestamp,
    )

    state.world = WorldKinematicState(
        position=position,
        velocity=velocity,
        frame="WORLD_FLU",
        transform_valid=valid,
        timestamp=timestamp,
    )

    state.flight = FlightState(
        armed=armed,
        heartbeat_timestamp=timestamp,
    )

    state.estimator = EstimatorState(
        horizontal_position_valid=True,
        vertical_position_valid=True,
        horizontal_velocity_valid=True,
        vertical_velocity_valid=True,
        attitude_valid=True,
        timestamp=timestamp,
    )

    state.reset = ResetState(
        odometry_reset_counter=reset_counter,
        timestamp=timestamp,
    )

    return state


def make_navigator():

    sender = FakeSender()

    navigator = PointNavigator(
        vehicle_name="body_4",
        transform=transform,
        target_guard=guard,
        sender=sender,
    )

    return navigator, sender


def start(navigator):

    return navigator.start(
        state=make_state(BASE_NS),
        target=TARGET,
        flight_authorized=True,
        airborne=True,
        offboard=False,
        now_ns=BASE_NS,
    )


def enter_hold(navigator):

    start(navigator)

    for i in range(33):

        now_ns = BASE_NS + i * STEP_NS

        result = navigator.update(
            make_state(now_ns),
            flight_authorized=True,
            airborne=True,
            offboard=False,
            now_ns=now_ns,
        )

    assert result.phase == P.WAIT_OFFBOARD

    now_ns = BASE_NS + 33 * STEP_NS

    result = navigator.update(
        make_state(now_ns),
        flight_authorized=True,
        airborne=True,
        offboard=True,
        now_ns=now_ns,
    )

    assert result.phase == P.HOLD

    return now_ns


# Test 1：没有飞行许可，禁止启动
navigator, sender = make_navigator()

try:

    navigator.start(
        make_state(BASE_NS),
        TARGET,
        flight_authorized=False,
        airborne=True,
        now_ns=BASE_NS,
    )

except RuntimeError:
    pass

else:
    raise AssertionError("Unauthorized start accepted")

assert len(sender.targets) == 0

print("[PASS] Unauthorized start rejected")


# Test 2：非法目标点
navigator, sender = make_navigator()

try:

    navigator.start(
        make_state(BASE_NS),
        Vector3(9.0, 0.0, 0.5),
        flight_authorized=True,
        airborne=True,
        now_ns=BASE_NS,
    )

except ValueError:
    pass

else:
    raise AssertionError("Unsafe target accepted")

print("[PASS] Out-of-bounds target rejected")


# Test 3：预发送及 Offboard 接管
navigator, sender = make_navigator()

now_ns = enter_hold(navigator)

assert navigator.streamer.sent_count >= 30

expected_hold = (
    transform.world_to_local_position(START)
)

assert all(
    target == expected_hold
    for target in sender.targets
)

print("[PASS] Prestream and HOLD verified")


# Test 4：开始导航
now_ns += STEP_NS

result = navigator.update(
    make_state(now_ns),
    flight_authorized=True,
    airborne=True,
    offboard=True,
    navigate_requested=True,
    now_ns=now_ns,
)

assert result.phase == P.NAVIGATING

print("[PASS] Navigation started")


# Test 5：完整轨迹执行
# 模拟飞机理想跟踪参考轨迹
for i in range(1, 401):

    now_ns += STEP_NS

    elapsed_s = (
        now_ns - navigator.trajectory_started_ns
    ) / 1e9

    sample = navigator.trajectory.sample(elapsed_s)

    state = make_state(
        now_ns,
        position=sample.position,
        velocity=sample.velocity,
    )

    result = navigator.update(
        state,
        flight_authorized=True,
        airborne=True,
        offboard=True,
        now_ns=now_ns,
    )

    assert result.phase != P.ABORTED, result.reason

    if result.completed:
        break

else:
    raise AssertionError("Navigation did not complete")

assert result.phase == P.HOLD

assert result.reference_world == TARGET

print("[PASS] Complete navigation verified")


# Test 6：最终目标持续保持
for i in range(20):

    now_ns += STEP_NS

    result = navigator.update(
        make_state(now_ns, position=TARGET),
        flight_authorized=True,
        airborne=True,
        offboard=True,
        now_ns=now_ns,
    )

    assert result.phase == P.HOLD
    assert result.completed

expected_target = (
    transform.world_to_local_position(TARGET)
)

assert sender.targets[-1] == expected_target

print("[PASS] Final target held")


# Test 7：所有发送目标的坐标转换和边界
for local in sender.targets:

    world = transform.local_to_world_position(local)

    assert guard.check_target(world).accepted

print("[PASS] All transmitted targets within bounds")

print("\n========== NORMAL NAVIGATION ==========")
print("Target:", TARGET)
print("Final local target:", sender.targets[-1])
print("Trajectory duration:", navigator.trajectory.duration)
print("Streamer:", navigator.streamer.get_statistics())
print("Completed:", result.completed)


# Test 8：EKF 重置计数变化
navigator, sender = make_navigator()
now_ns = enter_hold(navigator) + STEP_NS

count = len(sender.targets)

result = navigator.update(
    make_state(now_ns, reset_counter=182),
    flight_authorized=True,
    airborne=True,
    offboard=True,
    now_ns=now_ns,
)

assert result.phase == P.ABORTED
assert result.reason == "ESTIMATOR_RESET"
assert len(sender.targets) == count

print("[PASS] Estimator reset stops navigation")


# Test 9：坐标转换状态失效
navigator, sender = make_navigator()
now_ns = enter_hold(navigator) + STEP_NS

result = navigator.update(
    make_state(now_ns, valid=False),
    flight_authorized=True,
    airborne=True,
    offboard=True,
    now_ns=now_ns,
)

assert result.phase == P.ABORTED

print("[PASS] Invalid world state stops navigation")


# Test 10：当前位置越界
navigator, sender = make_navigator()
now_ns = enter_hold(navigator) + STEP_NS

result = navigator.update(
    make_state(
        now_ns,
        position=Vector3(3.1, 0.0, 0.4),
    ),
    flight_authorized=True,
    airborne=True,
    offboard=True,
    now_ns=now_ns,
)

assert result.phase == P.ABORTED

assert result.reason.startswith(
    "CURRENT_POSITION_OUT_OF_BOUNDS"
)

print("[PASS] Actual position boundary enforced")


# Test 11：Offboard 模式丢失
navigator, sender = make_navigator()
now_ns = enter_hold(navigator) + STEP_NS

result = navigator.update(
    make_state(now_ns),
    flight_authorized=True,
    airborne=True,
    offboard=False,
    now_ns=now_ns,
)

assert result.phase == P.ABORTED
assert result.reason == "OFFBOARD_MODE_LOST"

print("[PASS] Offboard loss stops navigation")


# Test 12：发送失败
navigator, sender = make_navigator()
now_ns = enter_hold(navigator) + STEP_NS

sender.success = False

result = navigator.update(
    make_state(now_ns),
    flight_authorized=True,
    airborne=True,
    offboard=True,
    now_ns=now_ns,
)

assert result.phase == P.ABORTED
assert result.reason == "TX_FAILED"

print("[PASS] Transmission failure stops navigation")


# Test 13：人工停止
navigator, sender = make_navigator()
now_ns = enter_hold(navigator) + STEP_NS

result = navigator.update(
    make_state(now_ns),
    flight_authorized=True,
    airborne=True,
    offboard=True,
    stop_requested=True,
    now_ns=now_ns,
)

assert result.phase == P.ABORTED
assert result.reason == "OPERATOR_STOP"

print("[PASS] Operator stop verified")


# Test 14：禁止自动恢复
count = len(sender.targets)

now_ns += STEP_NS

result = navigator.update(
    make_state(now_ns),
    flight_authorized=True,
    airborne=True,
    offboard=True,
    now_ns=now_ns,
)

assert result.phase == P.ABORTED
assert len(sender.targets) == count

print("[PASS] Automatic recovery prevented")

print("\n[PASS] All PointNavigator integration tests passed")
