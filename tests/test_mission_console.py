"""Offline regression tests for interactive formation control."""

import io
import math
import unittest

from contextlib import redirect_stdout
from vehicles.configuration import VehicleConfiguration
from vehicles.profiles import VehicleRegistry, VehicleProfile, FormationBinding
from formation.mission_roles import MissionRoleSnapshot
from types import SimpleNamespace as NS
from unittest.mock import patch

from state.vehicle_state import Vector3, DataTimestamp
from state.coordinate_transform import CoordinateTransform
from state.yaw_state import yaw_error

from safety.target_guard import FlightBounds, TargetGuard

from formation.combined_motion import MotionLimits
from formation.mission_reference import locked_to_motion
from formation.mission_state_machine import FormationMission
from formation.mission_console import MissionConsole
from formation.stopped_readiness import StoppedReadiness


class TestMissionConsole(unittest.TestCase):

    def mission_names(self):
        return ("body_4", "body_5")

    def setUp(self):
        self.names = self.mission_names()
        self.zero = Vector3(0.0, 0.0, 0.0)

        self.transforms = {
            name: CoordinateTransform(0.0, self.zero)
            for name in self.names
        }

        guard = TargetGuard(
            FlightBounds(
                minimum=Vector3(-3.0, -3.0, 0.1),
                maximum=Vector3(3.0, 3.0, 2.0),
                margin_m=0.05,
            )
        )

        self.targets = {}

        for i, name in enumerate(self.names):
            wp = Vector3(-0.6 + i * 1.2, 0.0, 1.0)
            lp = self.transforms[name].world_to_local_position(wp)
            yaw = math.radians(-90.0 + i * 5.0)

            self.targets[name] = (wp, lp, yaw)

        limits = MotionLimits()

        self.mission = FormationMission(guard, limits)

        self.mission.initialize_hold(
            locked_to_motion(
                self.names,
                self.targets,
                self.transforms,
            )
        )

        self.readiness = StoppedReadiness()

        with patch("sys.stdin") as stdin:
            stdin.isatty.return_value = True

            with redirect_stdout(io.StringIO()):
                self.console = MissionConsole(
                    self.mission,
                    self.names,
                    self.transforms,
                    guard,
                    limits,
                    self.readiness,
                )

        self.addCleanup(self.console.close)

    def tick(self, seconds, command=None, stale=False):
        now_ns = int(seconds * 1e9)

        timestamp = DataTimestamp(
            receive_time_ns=(
                now_ns - 200_000_000 if stale else now_ns
            )
        )

        data = {}

        for name, (wp, lp, yaw) in self.targets.items():
            state = NS(
                world=NS(
                    position=wp,
                    velocity=self.zero,
                    timestamp=timestamp,
                    transform_valid=True,
                ),
                attitude=NS(
                    angular_velocity=self.zero,
                    angular_velocity_timestamp=timestamp,
                ),
            )

            feedback = NS(
                armed=True,
                airborne=True,
                offboard=True,
                main_mode=6,
                heartbeat_fresh=True,
                landed_state_fresh=True,
            )

            data[name] = (
                state,
                feedback,
                NS(ready=True),
                NS(accepted=True),
                NS(local_yaw_rad=yaw),
            )

        separation = NS(
            accepted=True,
            receive_skew_ms=0.0,
        )

        output = io.StringIO()

        with patch("sys.stdin") as stdin:
            stdin.readline.return_value = (
                command + "\n" if command else ""
            )

            readable = [stdin] if command else []

            with patch(
                "formation.mission_console.select.select",
                return_value=(readable, [], []),
            ):
                with redirect_stdout(output):
                    refs, handover = self.console.update(
                        data,
                        separation,
                        now_ns,
                    )

        # Every tick must preserve the held references.
        for name in self.names:
            expected = self.targets[name]
            actual = refs[name]

            for i in (0, 1):
                self.assertLess(
                    math.dist(
                        expected[i].as_tuple(),
                        actual[i].as_tuple(),
                    ),
                    1e-8,
                )

            self.assertLess(
                abs(yaw_error(expected[2], actual[2])),
                1e-8,
            )

        self.assertEqual(self.mission.phase, "STOPPED")

        return handover, output.getvalue()

    def stabilize(self):
        for i in range(41):
            self.tick(10.0 + i * 0.05)

        self.assertTrue(self.readiness.ready)

    def test_status_and_normal_quit(self):
        handover, output = self.tick(10.0, "status")

        self.assertFalse(handover)
        self.assertIn("Phase: STOPPED", output)
        self.assertIn("Role: leader " + self.names[0], output)
        self.assertIn("Role: follower " + self.names[1], output)
        self.assertIn("Actual stopped: False", output)

        handover, output = self.tick(10.05, "quit")

        self.assertFalse(handover)
        self.assertIn("QUIT_DURING_ACTIVE_MOTION", output)

        for i in range(2, 41):
            self.tick(10.0 + i * 0.05)

        handover, output = self.tick(12.05, "status")

        self.assertFalse(handover)
        self.assertIn("Actual stopped: True", output)

        handover, output = self.tick(12.10, "quit")

        self.assertTrue(handover)

    def test_stale_feedback_rejects_quit(self):
        self.stabilize()

        handover, output = self.tick(
            12.05,
            "quit",
            stale=True,
        )

        self.assertFalse(handover)
        self.assertFalse(self.readiness.ready)
        self.assertIn("POSITION_STALE", self.readiness.reason)
        self.assertIn("QUIT_DURING_ACTIVE_MOTION", output)


class TestConfiguredMissionConsole(TestMissionConsole):
    def mission_names(self):
        registry = VehicleRegistry([
            VehicleProfile("v-a", "candidate-a", 11, 1, "192.0.2.11",
                           14550, 15011, True, "sitl"),
            VehicleProfile("v-b", "candidate-b", 12, 1, "192.0.2.12",
                           14550, 15012, True, "sitl"),
            VehicleProfile("v-c", "candidate-c", 13, 1, "192.0.2.13",
                           14550, 15013, True, "sitl"),
        ], source_system_id=245)
        initial = FormationBinding("v-a", "v-b", "sitl")
        # Fresh proposed session, never rebind an existing mission.
        selected = initial.swapped(registry).replaced(registry, follower_vehicle_id="v-c")
        config = VehicleConfiguration("127.0.0.1", 190, 1, registry, selected)
        snapshot = MissionRoleSnapshot.from_configuration(config, revision=2)
        self.assertEqual(snapshot.names, ("candidate-b", "candidate-c"))
        return snapshot.names


if __name__ == "__main__":
    unittest.main(verbosity=2)
