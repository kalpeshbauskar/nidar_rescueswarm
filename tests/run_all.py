#!/usr/bin/env python3
"""Run ALL Stage 1 tests with one command: python3 tests/run_all.py"""
import os
import subprocess
import sys
import tempfile

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SUITES = [
    ("nidar_ardupilot/test_core.py", [sys.executable, os.path.join(REPO_ROOT, "nidar_ardupilot/test_core.py")]),
    ("tests/test_survivor_count.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_survivor_count.py")]),
    ("tests/test_kit_share.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_kit_share.py")]),
    ("tests/test_stage1_unit.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_stage1_unit.py")]),
    ("tests/test_stage1_app.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_stage1_app.py")]),
    ("tests/test_round4.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_round4.py")]),
    ("tests/test_service_rtk_stage1.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_service_rtk_stage1.py")]),
    ("tests/test_service_page.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_service_page.py")]),
    ("tests/test_service_safety_fixes.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_service_safety_fixes.py")]),
    ("tests/test_rtk.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_rtk.py")]),
    ("tests/test_single_flight.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_single_flight.py")]),
    ("tests/test_live_data_step1.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_live_data_step1.py")]),
    ("tests/test_live_data_step2.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_live_data_step2.py")]),
    ("tests/test_review_findings.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_review_findings.py")]),
    ("tests/test_error_help.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_error_help.py")]),
    ("tests/test_backup_now.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_backup_now.py")]),
    ("tests/test_expert_mode.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_expert_mode.py")]),
    ("tests/test_motor_test.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_motor_test.py")]),
    ("tests/test_height_fence.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_height_fence.py")]),
    ("tests/test_gps_choice.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_gps_choice.py")]),
    ("tests/test_before_flight.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_before_flight.py")]),
    ("tests/test_flight_log.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_flight_log.py")]),
    ("tests/test_flight_report.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_flight_report.py")]),
    ("tests/test_air_alarm.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_air_alarm.py")]),
    ("tests/test_mission_record.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_mission_record.py")]),
    ("tests/test_offline.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_offline.py")]),
    ("tests/test_theme.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_theme.py")]),
    ("tests/test_video_rec.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_video_rec.py")]),
    ("tests/test_realistic_missions.py", [sys.executable, os.path.join(REPO_ROOT, "tests/test_realistic_missions.py")]),
]


def main():
    ok = True
    # Tests must never touch the operator's own ~/.nidar_gcs files
    env = dict(os.environ, HOME=tempfile.mkdtemp(prefix="gcs_tests_home_"),
               PYTHONUSERBASE=os.environ.get("PYTHONUSERBASE") or os.path.expanduser("~/.local"))
    for name, cmd in SUITES:
        print(f"\n==================== {name} ====================", flush=True)
        res = subprocess.run(cmd, cwd=REPO_ROOT, env=env)
        if res.returncode != 0:
            print(f"FAIL: {name} (exit {res.returncode})", flush=True)
            ok = False
        else:
            print(f"PASS: {name}", flush=True)
    print("\n============================================================")
    print("OVERALL:", "ALL SUITES PASSED" if ok else "SOME TESTS FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
