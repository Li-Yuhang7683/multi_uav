"""Run only explicitly reviewed offline regressions, never broad discovery."""
import argparse
from pathlib import Path
import runpy
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CASES = (
    "tests/test_mission_console.py",
    "tests/test_vehicle_profiles.py",
    "tests/test_vehicle_configuration.py",
    "tests/test_mission_roles.py",
    "tests/test_configuration_inspection.py",
    "tests/test_mission_configuration.py",
    "tests/test_localization_models.py",
    "tests/test_localization_references.py",
    "tests/test_localization_adapters.py",
    "tests/test_localization_diagnostics.py",
    "tests/test_geometry_models.py",
    "tests/test_fence_models.py",
    "tests/test_fence_inspection.py",
    "tests/test_geometry_display.py",
    "tests/test_geometry_configuration.py",
    "tests/test_relative_sequence.py",
    "tests/test_relative_task.py",
    "tests/test_relative_preview.py",
    "tests/test_relative_mission.py",
    "tests/test_relative_rehearsal.py",
    "tests/test_relative_simulation.py",
    "tests/test_relative_ground_preview.py",
    "scripts/test_point_navigator.py",
    "scripts/test_waypoint_session.py",
    "scripts/test_yaw_waypoint_session.py",
    "scripts/test_feedback_hold.py",
    "tests/test_uav_target_endpoints.py",
    "tests/test_relative_navigator.py",
    "tests/test_relative_odometry_reset.py",
    "tests/test_final_arrival.py",
    "tests/test_relative_console.py",
    "tests/test_relative_tui.py",
    "tests/test_airborne_entry_readiness.py",
    "tests/test_airborne_hover_check.py",
    "tests/test_relative_manual_site.py",
    "tests/test_relative_waypoint_edit.py",
    "tests/test_vision_target_stream.py",
    "tests/test_offline_workbench.py",
    "tests/test_web_flight_session.py",
    "tests/test_capture_unload.py",
    "tests/test_flight_handover.py",
    "tests/test_workbench_plans.py",
    "tests/test_workbench_precision.py",
    "tests/test_visual_yaw_preview.py",
    "tests/test_visual_yaw_hover.py",
    "tests/test_visual_yaw_entry.py",
    "tests/test_visual_yaw_at_target.py",
    "tests/test_relative_visual_yaw.py",
    "tests/test_relative_flight_log.py",
    "tests/test_flight_archive.py",
)


def run_case(path):
    # Defense in depth for these trusted Python tests, not an OS sandbox.
    # Fail even if a test catches the exception from a forbidden operation.
    blocked = []

    def audit(event, args):
        if event.startswith("socket.") or event in {
            "subprocess.Popen", "os.system", "os.posix_spawn",
            "os.fork", "os.forkpty", "os.exec",
        }:
            blocked.append(event)
            raise RuntimeError(f"Offline regression forbids {event}")

    sys.addaudithook(audit)
    sys.path.insert(0, str(ROOT))
    sys.argv = [str(ROOT / path)]
    try:
        runpy.run_path(str(ROOT / path), run_name="__main__")
    finally:
        if blocked:
            raise RuntimeError(f"Forbidden operations attempted: {blocked}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, help="Run one reviewed case")
    args = parser.parse_args()
    if args.case:
        run_case(args.case)
        return 0

    failed = []
    for path in CASES:
        print(f"\n========== {path} ==========", flush=True)
        try:
            result = subprocess.run(
                [sys.executable, "-I", "-B", str(Path(__file__).resolve()),
                 "--case", path],
                cwd=ROOT,
                timeout=60,
                check=False,
            )
            if result.returncode:
                failed.append(path)
                print(f"[FAIL] {path}: exit {result.returncode}", flush=True)
            else:
                print(f"[PASS] {path}", flush=True)
        except subprocess.TimeoutExpired:
            failed.append(path)
            print(f"[FAIL] {path}: timeout", flush=True)

    print(f"\nOffline regression: {len(CASES) - len(failed)}/{len(CASES)} passed")
    for path in failed:
        print(f"  FAILED: {path}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
