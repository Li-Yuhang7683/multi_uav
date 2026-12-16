"""Standalone ideal-feedback console tests, no transport."""
import io
import unittest
from contextlib import redirect_stdout

from scripts.relative_simulation import RelativeSimulation, run_console
from formation.relative_sequence import STAGES, ReviewStatus


class ConsoleTests(unittest.TestCase):
    def run_commands(self, commands):
        sim = RelativeSimulation()
        output = io.StringIO()
        with redirect_stdout(io.StringIO()):
            result = run_console(sim,io.StringIO(commands),output)
        self.assertFalse(sim.nav.streamer.running)
        return sim,result,output.getvalue()

    def test_all_five_stages(self):
        sim,result,log = self.run_commands("next\n"*5)
        self.assertEqual(result,0,log)
        self.assertEqual(sim.rehearsal.completed,STAGES)
        self.assertIs(sim.rehearsal.review.status,ReviewStatus.REHEARSAL_COMPLETE)
        self.assertIn("completed=5/5",log)
        self.assertGreater(sim.count,0)
        with self.assertRaises(ValueError):
            sim.advance()

    def test_status_and_invalid_command_do_not_advance(self):
        sim,result,log = self.run_commands("status\nunknown\nstop\nnext\n")
        self.assertEqual(result,0)
        self.assertEqual(sim.rehearsal.completed,())
        self.assertEqual(sim.count,0)
        self.assertIn("Unknown or unavailable command",log)
        self.assertIs(sim.rehearsal.review.status,ReviewStatus.STOPPED)

    def test_stop_after_first_stage(self):
        sim,result,log = self.run_commands("next\nstop\nnext\n")
        self.assertEqual(result,0,log)
        self.assertEqual(sim.rehearsal.completed,STAGES[:1])
        self.assertIs(sim.rehearsal.review.status,ReviewStatus.STOPPED)
        count = sim.count
        with self.assertRaises(ValueError):
            sim.advance()
        self.assertEqual(sim.count,count)

    def test_reference_loss(self):
        sim,result,log = self.run_commands("next\nfault\nnext\n")
        self.assertEqual(result,1,log)
        self.assertEqual(sim.rehearsal.completed,STAGES[:1])
        self.assertIs(sim.rehearsal.review.status,ReviewStatus.FAULT)
        self.assertIn("REFERENCE_POSE_MISSING_OR_INVALID",log)

    def test_eof_cleans_up(self):
        sim,result,log = self.run_commands("next\n")
        self.assertEqual(result,0,log)
        self.assertEqual(sim.rehearsal.completed,STAGES[:1])
        self.assertIs(sim.rehearsal.review.status,ReviewStatus.STOPPED)
        self.assertIn("FINAL SIMULATION status=STOPPED",log)


if __name__ == "__main__":
    unittest.main(verbosity=2)
