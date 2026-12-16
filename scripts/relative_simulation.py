"""Fixed synthetic console demonstration. Never connects to aircraft or SITL.

Run from repository root: python -m scripts.relative_simulation
No real transport, configuration loading, wall-clock flight loop or flight authority.
"""
import math
import sys

from state.vehicle_state import (
    Vector3, VehicleState, DataTimestamp, LocalKinematicState,
    WorldKinematicState, FlightState, EstimatorState, ResetState,
    AttitudeState, EulerAngles,
)
from state.coordinate_transform import CoordinateTransform
from state.yaw_state import yaw_error
from safety.target_guard import FlightBounds, TargetGuard
from controller.offboard_state_machine import OffboardPhase
from controller.yaw_waypoint_navigator import YawWaypointNavigator
from formation.relative_task import RelativeTask, HorizontalOffset
from formation.relative_preview import IllustrativePose, illustrate
from formation.relative_rehearsal import OfflineRehearsal, MockOutcome
from formation.relative_sequence import Stage, ReviewStatus
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from localization.diagnostics import DiagnosticReport
from vehicles.profiles import VehicleProfile, VehicleRegistry

# Existing regression fixture, not measurements or approved flight limits.
START = Vector3(-.30,-.75,.78)
ZERO = Vector3(0,0,0)
STEP_NS = 50_000_000
transform = CoordinateTransform(local_x_yaw_rad=0.0,translation=ZERO)
guard = TargetGuard(FlightBounds(
    minimum=Vector3(-1.03,-1.48,.10),maximum=Vector3(.43,-.03,1.30),
    margin_m=.05,world_frame="WORLD_FLU"))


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
        name="simulation-follower",
        sys_id=42,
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



class RelativeSimulation:
    """Bounded ideal-feedback demonstration; no externally supplied sender."""

    def __init__(self):
        registry = VehicleRegistry((
            VehicleProfile("sim-leader","simulation-leader",41,1,"192.0.2.1",14550,15001,True,"sitl"),
            VehicleProfile("sim-follower","simulation-follower",42,1,"192.0.2.2",14550,15002,True,"sitl"),
        ),source_system_id=245)
        catalog = LocalizationCatalog(
            (MissionFrame("demo","sitl","WORLD_FLU","synthetic-origin","SITE_RELATIVE"),),
            (LocalizationAssignment("sim-leader","demo"),LocalizationAssignment("sim-follower","demo")))
        self.leader = IllustrativePose("sim-leader","demo",Vector3(-.30,-1.35,.45),math.pi/2)
        follower = IllustrativePose("sim-follower","demo",START,0)
        task = RelativeTask("sim-leader","sim-follower","demo",0,.5,
                            HorizontalOffset(.6,.35),.2,HorizontalOffset(.75,.15))
        self.preview = illustrate(task,self.leader,follower,catalog,registry)
        self.rehearsal = OfflineRehearsal(task,self.leader,follower,catalog,registry)
        self.now = 1_000_000_000
        self.position = self.last_position = START
        self.local_yaw = self.last_yaw = 0.0
        self.count = 0
        self.offboard = False
        self.state = make_state(self.now,START,ZERO,0.0,0.0)
        self.nav = YawWaypointNavigator(
            vehicle_name="simulation-follower",transform=transform,target_guard=guard,
            sender=self._memory_sender,target_yaw_rad=self.preview[0].world_yaw_rad)

    def _memory_sender(self,x,y,z,*,yaw):
        self.last_position = transform.local_to_world_position(Vector3(x,y,z))
        self.last_yaw = yaw
        self.count += 1
        return True

    def _tick(self, *, navigate=False):
        self.now += STEP_NS
        old_p,old_yaw = self.position,self.local_yaw
        self.position,self.local_yaw = self.last_position,self.last_yaw
        dt = STEP_NS/1e9
        velocity = Vector3(*((p-q)/dt for p,q in zip(self.position.as_tuple(),old_p.as_tuple())))
        self.state = make_state(self.now,self.position,velocity,self.local_yaw,
                                yaw_error(self.local_yaw,old_yaw)/dt)
        if self.nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD:
            self.offboard = True
        self.rehearsal.inspect_leader(self.leader,DiagnosticReport("NO_ANOMALY_UNVERIFIED",(),0),
                                     position_limit_m=.25,yaw_limit_rad=.25)
        result = self.nav.update(
            self.state,flight_authorized=True,airborne=True,offboard=self.offboard,
            navigate_requested=navigate and not self.rehearsal.review.terminal,
            stop_requested=self.rehearsal.review.terminal,now_ns=self.now)
        if result.phase is OffboardPhase.ABORTED:
            raise RuntimeError("Simulation controller: "+result.reason)
        return result

    def advance(self):
        """One explicit confirmation runs one bounded synthetic stage."""
        if self.rehearsal.review.terminal:
            raise ValueError("Simulation is terminal")
        stage = self.rehearsal.review.stage
        index = len(self.rehearsal.completed)
        record = self.rehearsal.confirm(stage)
        try:
            if stage is Stage.ALIGN_YAW:
                self.nav.start(self.state,self.preview[1].world_position_m,
                               flight_authorized=True,airborne=True,offboard=False,now_ns=self.now)
            elif index > 1:
                if not self.nav.prepare_next_target(
                    self.state,record.world_position_m,flight_authorized=True,
                    airborne=True,offboard=True,now_ns=self.now):
                    raise RuntimeError("Synthetic hold not stable")
            for _ in range(600):
                result = self._tick(navigate=stage is not Stage.ALIGN_YAW)
                reached = self.nav.yaw_aligned if stage is Stage.ALIGN_YAW else result.completed
                if reached and result.phase is OffboardPhase.HOLD:
                    break
            else:
                raise RuntimeError("Synthetic stage timeout")
            # Advance ideal hold for a bounded interval; no waiting wall-clock loop.
            for _ in range(20):
                result = self._tick()
                if result.phase is not OffboardPhase.HOLD:
                    raise RuntimeError("Unexpected synthetic hold phase")
            if math.dist(self.position.as_tuple(),record.world_position_m.as_tuple()) > 1e-9:
                raise RuntimeError("Synthetic endpoint mismatch")
            self.rehearsal.record_mock_outcome(stage,MockOutcome.ARRIVED)
            if self.rehearsal.review.terminal:
                self.nav.streamer.stop()
            return stage
        except BaseException:
            self.close()
            raise

    def inject_reference_loss(self):
        if not self.rehearsal.review.terminal:
            self.rehearsal.inspect_leader(None,None,position_limit_m=.25,yaw_limit_rad=.25)
            self.nav.streamer.stop()

    def close(self):
        self.rehearsal.stop()
        self.nav.streamer.stop()

    def status(self):
        review = self.rehearsal.review
        return (f"SIMULATION status={review.status.value} stage={review.stage.value} "
                f"completed={len(self.rehearsal.completed)}/5 memory_refs={self.count} "
                f"streaming={self.nav.streamer.running} "
                f"reason={self.rehearsal.termination or '-'}")


def run_console(sim, source, output):
    print("SYNTHETIC DEMO ONLY | no aircraft / no UDP / no flight authority",file=output)
    print("Commands: next | status | fault | stop | quit",file=output)
    print(sim.status(),file=output,flush=True)
    try:
        for line in source:
            cmd = line.strip().lower()
            if cmd in ("stop","quit"):
                sim.close()
            elif cmd == "fault":
                sim.inject_reference_loss()
            elif cmd == "next" and not sim.rehearsal.review.terminal:
                stage = sim.advance()
                print("SIMULATED stage complete:",stage.value,file=output)
            elif cmd != "status":
                print("Unknown or unavailable command",file=output)
            print(sim.status(),file=output,flush=True)
            if sim.rehearsal.review.terminal:
                break
        return 1 if sim.rehearsal.review.status is ReviewStatus.FAULT else 0
    except KeyboardInterrupt:
        print("Simulation interrupted",file=output)
        return 130
    except Exception as exc:
        print("SIMULATION_ERROR:",str(exc),file=output)
        return 1
    finally:
        sim.close()
        print("FINAL",sim.status(),file=output,flush=True)


def main():
    if len(sys.argv) != 1:
        print("This demo accepts no connection or configuration arguments.",file=sys.stderr)
        return 2
    return run_console(RelativeSimulation(),sys.stdin,sys.stdout)


if __name__ == "__main__":
    raise SystemExit(main())
