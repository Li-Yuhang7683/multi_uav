"""Offline API workspace contract, no network dependency."""
from dataclasses import asdict
import unittest
from web.mission_preview import MissionPreview
from formation.relative_task import RelativeWaypoint


class PreviewTests(unittest.TestCase):
    def test_preplan_and_edit_at_arrival(self):
        workspace=MissionPreview()
        snap=workspace.snapshot()
        data=snap["plan"]
        data["waypoints"]=[asdict(RelativeWaypoint(1,1,.5,90)),
                           asdict(RelativeWaypoint(2,1,.6,90))]
        snap=workspace.configure(snap["revision"],data,snap["limits"])
        snap=workspace.action(snap["revision"],"start")
        for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND"):
            snap=workspace.action(snap["revision"],"next")
            self.assertEqual(snap["stage"],stage)
            self.assertFalse(snap["can_edit_next"])
            snap=workspace.action(snap["revision"],"simulate_arrival")
        self.assertTrue(snap["can_edit_next"])
        old=snap["revision"]
        snap=workspace.edit(old,"replace_next","DESCEND",
                           asdict(RelativeWaypoint(3,0,.6,90)))
        self.assertEqual(snap["stage"],"DESCEND")
        self.assertEqual(snap["plan"]["waypoints"][0]["forward_m"],3)
        self.assertEqual(snap["plan"]["waypoints"][1]["forward_m"],2)
        with self.assertRaisesRegex(ValueError,"STALE"):
            workspace.edit(old,"insert_next","DESCEND",asdict(RelativeWaypoint(1,0,.5,90)))
        for stage in ("P1","P2"):
            snap=workspace.action(snap["revision"],"next")
            self.assertEqual(snap["stage"],stage)
            snap=workspace.action(snap["revision"],"simulate_arrival")
        self.assertEqual(snap["status"],"FINAL_HOLD")
        snap=workspace.edit(snap["revision"],"insert_next","P2",asdict(RelativeWaypoint(0,2,.5,90)))
        self.assertEqual(snap["next_stage"],"P3")
        self.assertEqual(snap["stage"],"P2")
        self.assertFalse(snap["flight_commands_enabled"])

    def test_active_configuration_and_early_edit_rejected(self):
        workspace=MissionPreview()
        snap=workspace.action(0,"start")
        with self.assertRaisesRegex(ValueError,"ALREADY_STARTED"):
            workspace.configure(snap["revision"],snap["plan"],snap["limits"])
        snap=workspace.action(snap["revision"],"next")
        with self.assertRaises(ValueError):
            workspace.edit(snap["revision"],"insert_next","ALIGN_YAW",asdict(RelativeWaypoint(2,0,.5,90)))
        snap=workspace.action(snap["revision"],"reset")
        self.assertFalse(snap["started"])


if __name__=="__main__":
    unittest.main()
