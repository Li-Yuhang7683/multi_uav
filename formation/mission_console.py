"""Interactive command scheduling for FormationMission."""

import math
import select
import sys

from copy import copy
from concurrent.futures import ThreadPoolExecutor

from formation.mission_state_machine import (
    FormationMission,
    prepare_scheduled_stop,
)

from formation.mission_reference import motion_to_targets
from formation.mission_roles import ordered_role_labels
from scripts.run_formation_mission import parse_goal


class MissionConsole:

    HELD_PHASES = (
        "READY",
        "STOPPED",
        "COMPLETED",
    )

    def __init__(
        self,
        mission,
        names,
        transforms,
        guard,
        limits,
        readiness,
    ):

        if not sys.stdin.isatty():
            raise RuntimeError("INTERACTIVE_TERMINAL_REQUIRED")

        self.mission = mission
        self.names = tuple(names)
        self.transforms = transforms
        self.guard = guard
        self.limits = limits
        self.readiness = readiness

        self.executor = ThreadPoolExecutor(
            max_workers=1
        )

        self.pending = None
        self.stop_at = None

        self.stop_wait_since_ns = None
        self.actual_stop_timeout_s = 10.0

        print("\n========== MISSION CONSOLE ==========")
        print("plan X Y Z YAW DX DY DZ DYAW")
        print("start")
        print("stop")
        print("replan X Y Z YAW DX DY DZ DYAW")
        print("status")
        print("quit")
        print("=====================================")
        print("mission> ", end="", flush=True)

    def close(self):

        if self.pending is not None:
            self.pending[1].cancel()

        self.executor.shutdown(
            wait=False,
            cancel_futures=True,
        )

    def targets(self, motion):

        return motion_to_targets(
            motion,
            self.names,
            self.transforms,
            self.guard,
            self.limits,
        )

    def build_candidate(self, source, goal):

        # This worker never accesses the fleet or
        # sends position targets.

        if source.phase == "READY":

            candidate = FormationMission(
                self.guard,
                self.limits,
            )

            plan = candidate.prepare(
                source.reference,
                *goal,
            )

        else:

            candidate = copy(source)
            plan = candidate.replan(*goal)

        count = math.ceil(plan.duration / 0.02)

        for i in range(count + 1):

            self.targets(
                plan.sample(
                    min(i * 0.02, plan.duration)
                )
            )

        # A replacement plan must begin at the held
        # reference without a position or yaw jump.

        before = self.targets(source.reference)
        after = self.targets(candidate.reference)

        for name in self.names:

            if math.dist(
                before[name][0].as_tuple(),
                after[name][0].as_tuple(),
            ) > 1e-8:

                raise ValueError(
                    name + ":REPLAN_POSITION_DISCONTINUITY"
                )

            delta = after[name][2] - before[name][2]

            if abs(math.atan2(
                math.sin(delta),
                math.cos(delta),
            )) > 1e-8:

                raise ValueError(
                    name + ":REPLAN_YAW_DISCONTINUITY"
                )

        return candidate

    def process_pending(self, now_s, actual_stopped):

        if self.pending is None:
            return

        kind, future, original_phase = self.pending

        if kind == "STOP":

            if now_s < self.stop_at:
                return

            if not future.done():
                raise RuntimeError(
                    "STOP_PLANNING_DEADLINE_MISSED"
                )

            prepared = future.result()

            if (
                self.mission.elapsed_s
                > prepared.stop_plan.start_phase_s + 1e-9
            ):
                raise RuntimeError(
                    "STOP_REFERENCE_ALREADY_PASSED"
                )

            if not self.mission.commit_prepared_stop(
                prepared,
                now_s,
                safety_ok=True,
            ):
                raise RuntimeError(
                    "STOP_COMMIT_FAILED:"
                    + self.mission.reason
                )

            self.pending = None
            self.stop_at = None

            print("[ACK] STOPPING", flush=True)
            return

        if not future.done():
            return

        self.pending = None

        try:

            candidate = future.result()

            if not actual_stopped:
                raise ValueError(
                    "ACTUAL_STOP_NOT_CONFIRMED"
                )

            if self.mission.phase != original_phase:
                raise ValueError(
                    "MISSION_PHASE_CHANGED"
                )

            candidate.last_time_s = now_s

            self.mission = candidate

            print(
                "[ACK] Mission READY",
                "Duration(s):", candidate.plan.duration,
                flush=True,
            )

        except (ValueError, RuntimeError) as exc:

            print("[REJECTED]", exc, flush=True)

    def process_command(
        self,
        parts,
        now_s,
        actual_stopped,
    ):

        command = parts[0].lower()
        mission = self.mission

        if command == "status" and len(parts) == 1:

            print("Phase:", mission.phase)
            print("Actual stopped:", actual_stopped)
            print("Stop reason:", self.readiness.reason)
            print("Elapsed(s):", mission.elapsed_s)
            print("Planning pending:", self.pending is not None)
            for role, name in ordered_role_labels(self.names):
                print("Role:", role, name)

            for name, ref in self.targets(
                mission.reference
            ).items():

                print(
                    name,
                    "WORLD:", ref[0].as_tuple(),
                    "LOCAL:", ref[1].as_tuple(),
                    "LOCAL YAW:", math.degrees(ref[2]),
                )

            return False

        if command == "quit" and len(parts) == 1:

            if (
                mission.phase in self.HELD_PHASES
                and actual_stopped
            ):
                return True

            raise ValueError(
                "QUIT_DURING_ACTIVE_MOTION"
            )

        if self.pending is not None:
            raise ValueError("PLANNING_IN_PROGRESS")

        if command == "start" and len(parts) == 1:

            if mission.phase != "READY":
                raise ValueError("MISSION_NOT_READY")

            if not actual_stopped:
                raise ValueError(
                    "ACTUAL_STOP_NOT_CONFIRMED"
                )

            if not mission.start(
                now_s,
                approved=True,
                safety_ok=True,
            ):
                raise RuntimeError(
                    "MISSION_START_FAILED:"
                    + mission.reason
                )

            self.readiness.reset()

            print("[ACK] RUNNING", flush=True)

        elif command == "stop" and len(parts) == 1:

            if mission.phase != "RUNNING":
                raise ValueError("MISSION_NOT_RUNNING")

            elapsed = now_s - mission.started_s
            remaining = mission.plan.duration - elapsed

            if remaining <= 0.50:

                print(
                    "[ACK] Natural trajectory stop imminent",
                    flush=True,
                )

                return False

            # Prepare the stop for a future phase.
            start_phase = elapsed + 0.25

            self.stop_at = (
                mission.started_s + start_phase
            )

            future = self.executor.submit(
                prepare_scheduled_stop,
                mission.plan,
                start_phase,
                self.guard,
                self.limits,
            )

            self.pending = (
                "STOP",
                future,
                mission.phase,
            )

            print("[PLANNING] Smooth stop", flush=True)

        elif command in ("plan", "replan"):

            allowed = (
                self.HELD_PHASES
                if command == "plan"
                else ("STOPPED", "COMPLETED")
            )

            if mission.phase not in allowed:
                raise ValueError(
                    "INVALID_PLANNING_PHASE"
                )

            if not actual_stopped:
                raise ValueError(
                    "ACTUAL_STOP_NOT_CONFIRMED"
                )

            goal = parse_goal(parts)

            future = self.executor.submit(
                self.build_candidate,
                copy(mission),
                goal,
            )

            self.pending = (
                "PLAN",
                future,
                mission.phase,
            )

            print("[PLANNING] Mission", flush=True)

        else:

            raise ValueError(
                "UNKNOWN_OR_INVALID_COMMAND"
            )

        return False

    def update(
        self,
        data,
        separation,
        now_ns,
    ):

        now_s = now_ns / 1e9

        mission = self.mission

        if mission.phase in self.HELD_PHASES:

            actual_stopped = self.readiness.update(
                data,
                self.targets(mission.reference),
                separation,
                now_ns,
            )

            if actual_stopped:

                self.stop_wait_since_ns = None

            else:

                if self.stop_wait_since_ns is None:

                    self.stop_wait_since_ns = now_ns

                waiting_s = (
                    now_ns - self.stop_wait_since_ns
                ) / 1e9

                if waiting_s >= self.actual_stop_timeout_s:

                    reason = (
                        "ACTUAL_STOP_TIMEOUT:"
                        + self.readiness.reason
                    )

                    self.mission.abort(reason)

                    raise RuntimeError(reason)

        else:

            self.readiness.reset()
            actual_stopped = False
            self.stop_wait_since_ns = None

        self.process_pending(
            now_s,
            actual_stopped,
        )

        handover = False

        if select.select(
            [sys.stdin], [], [], 0
        )[0]:

            line = sys.stdin.readline()

            if not line:
                raise RuntimeError("CONSOLE_EOF")

            parts = line.strip().split()

            if parts:

                try:

                    handover = self.process_command(
                        parts,
                        now_s,
                        actual_stopped,
                    )

                except ValueError as exc:

                    print("[REJECTED]", exc, flush=True)

                print("mission> ", end="", flush=True)

        # Prepared stop is committed before this tick,
        # preventing a later tick of the original plan.

        motion = self.mission.tick(
            now_s,
            safety_ok=True,
        )

        if (
            motion is None
            or self.mission.phase == "ABORTED"
        ):
            raise RuntimeError(
                "MISSION_ABORTED:"
                + self.mission.reason
            )

        return self.targets(motion), handover
