#!/usr/bin/env python3
"""Unified repository entrypoint for tests, simulation, mission, diagnostics, arm, lidar, and chassis."""

import os
import subprocess
import sys


ROOT_DIR = os.path.dirname(os.path.abspath(__file__))

COMMANDS = {
    "test": "Run offline mission unit tests and arm kinematics check",
    "sim": "Run offline 7-phase mission simulation",
    "mission": "Run mission/mission_node.py (--preview, --execute, --manual, --arm)",
    "diag": "Run mission/diagnostics.py (scan-diag, capture-audit, capture-fixed-pose, plot-scan, plot-audit)",
    "arm": "Run dolphin_arm/tools/arm_serial_test.py (status, clear, pick, place, reset, axis)",
    "lidar": "Run radar_raw_publisher.py (--port, --baudrate)",
    "chassis": "Run chassis_fix/mecanum_closed_loop.py",
}


def _print_help():
    print("Usage: python run.py <command> [args...]\n")
    print("Commands:")
    for name, description in COMMANDS.items():
        print("  %-9s %s" % (name, description))
    print("\nPass --help after any forwarding command (e.g. 'python run.py mission --help').")


def _run_step(args, cwd=ROOT_DIR):
    return subprocess.run([sys.executable, *args], cwd=cwd).returncode


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if not args or args[0] in ("-h", "--help", "help"):
        _print_help()
        return 0

    command = args[0]
    rest = args[1:]

    if command == "test":
        if rest:
            print("Note: 'test' takes no extra arguments.", file=sys.stderr)
            return 2
        rc = _run_step(
            ["-m", "unittest", "-v", "test_mission_core.py"],
            cwd=os.path.join(ROOT_DIR, "mission"),
        )
        if rc != 0:
            return rc
        return _run_step(
            [os.path.join("tools", "kin_check.py")],
            cwd=os.path.join(ROOT_DIR, "dolphin_arm"),
        )

    if command == "sim":
        return _run_step(
            ["simulate_mission.py", *rest],
            cwd=os.path.join(ROOT_DIR, "mission"),
        )

    script_map = {
        "mission": os.path.join(ROOT_DIR, "mission", "mission_node.py"),
        "diag": os.path.join(ROOT_DIR, "mission", "diagnostics.py"),
        "arm": os.path.join(ROOT_DIR, "dolphin_arm", "tools", "arm_serial_test.py"),
        "lidar": os.path.join(ROOT_DIR, "radar_raw_publisher.py"),
        "chassis": os.path.join(ROOT_DIR, "chassis_fix", "mecanum_closed_loop.py"),
    }
    if command in script_map:
        return _run_step([script_map[command], *rest], cwd=ROOT_DIR)

    print("Unknown command: %s\n" % command, file=sys.stderr)
    _print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
