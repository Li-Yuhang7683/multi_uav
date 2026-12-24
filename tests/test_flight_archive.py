"""Check the WebUI flight history using disposable local archives only."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from uuid import uuid4

from scripts.relative_flight_log import RelativeFlightLog
from web.flight_archive import FlightArchive, history


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.logs = Path(tmp.name)
        self.root = self.logs / "flights"

    def start(self, name):
        archive = FlightArchive(self.logs, uuid4().hex)
        writer = archive.start(dict(name=str(name), pair={}), 1_000_000_000, RelativeFlightLog)
        writer.close()
        return archive

    def finish(self, archive):
        archive.finish(world=None, now=2_000_000_000, reason="OPERATOR_STOP", error=None,
                       request="SERVICE_SHUTDOWN", latest=dict(age=float("inf")),
                       csv=dict(written=0, dropped=0, error=False))

    def test_rotate_on_start_in_sequence_order_even_if_timestamp_changes(self):
        items = []
        for name in range(1, 8):
            archive = self.start(name)
            items.append(archive)
            self.assertTrue(archive.csv.is_file())
            self.assertEqual(len(list(self.root.iterdir())), min(name, 5))
            saved = history(self.logs)
            self.assertEqual([r["name"] for r in saved],
                             [str(n) for n in range(name, max(0, name-5), -1)])
            self.assertEqual(saved[0]["status"], "OPEN")
            self.assertIsNone(saved[0]["exit_reason"])
            self.assertEqual([a.folder.exists() for a in items],
                             [False]*max(0, name-5)+[True]*min(name, 5))
            self.finish(archive)
            os.utime(archive.folder, (100-name, 100-name))
        row = history(self.logs)[0]
        self.assertEqual(row["status"], "CLOSED")
        self.assertEqual(row["stop_request"], "SERVICE_SHUTDOWN")
        self.assertEqual(row["elapsed_s"], 1)
        self.assertNotIn("last_snapshot", row)
        self.assertIsNone(json.loads((archive.folder/"summary.json").read_text())["last_snapshot"]["age"])

    def test_rotation_leaves_unrelated_and_legacy_data_alone(self):
        first = self.start(1)
        legacy = self.logs / "dual_visual_previous.csv"
        other = self.root / ("20010101_000000_" + uuid4().hex)
        other.mkdir()
        broken = other / "summary.json"
        link = self.root / ("20010101_000000_" + uuid4().hex)
        link.symlink_to(other, target_is_directory=True)
        note = first.folder / "notes.txt"
        for path in (legacy, broken, note):
            path.write_text("保留")
        for i in range(2, 7):
            self.start(i)
        self.assertEqual(len(history(self.logs)), 5)
        self.assertFalse(first.csv.exists())
        self.assertFalse((first.folder / "summary.json").exists())
        self.assertTrue(link.is_symlink())
        for path in (legacy, broken, note):
            self.assertEqual(path.read_text(), "保留")

    def test_failed_creation_does_not_evict_any_record(self):
        archives = [self.start(i) for i in range(5)]
        before = history(self.logs)
        for target in ("web.flight_archive._write", "scripts.relative_flight_log.RelativeFlightLog.__init__"):
            with self.subTest(target=target), patch(target, side_effect=OSError("disk full")):
                with self.assertRaisesRegex(OSError, "disk full"):
                    self.start(6)
                self.assertEqual(history(self.logs), before)
                self.assertEqual(len(list(self.root.iterdir())), 5)
                self.assertTrue(all(a.csv.is_file() for a in archives))

    def test_incomplete_close_preserves_start_manifest(self):
        item = self.start(1)
        with patch.object(Path, "replace", side_effect=OSError("disk full")):
            with self.assertRaisesRegex(OSError, "disk full"):
                self.finish(item)
        self.assertEqual(history(self.logs)[0]["status"], "OPEN")
        self.assertEqual({p.name for p in item.folder.iterdir()}, {"telemetry.csv", "summary.json"})

    def test_symlink_log_root_is_rejected(self):
        target = self.logs / "unrelated"
        target.mkdir()
        self.root.symlink_to(target, target_is_directory=True)
        with self.assertRaises(ValueError):
            self.start(1)
        self.assertFalse(list(target.iterdir()))


if __name__ == "__main__":
    unittest.main()
