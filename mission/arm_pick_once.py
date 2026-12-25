#!/usr/bin/env python3
"""Validate and execute one MC02 PICK command without controlling the chassis."""

import argparse
import json
import os

from mecanum_mission_core import calibrated_arm_inverse
from mission_node import ArmClient


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config",
        default="/home/clbrobot/mecanum_mission/mission_config.json",
    )
    parser.add_argument("--x", type=float, default=-220.86)
    parser.add_argument("--y", type=float, default=None)
    parser.add_argument("--z", type=float, default=15.12)
    args = parser.parse_args()

    with open(args.config, "r", encoding="utf-8") as handle:
        config = json.load(handle)
    arm = config["arm"]
    pick_y = float(arm["pick_y_mm"]) if args.y is None else args.y
    lift = float(arm["calibration"]["pick_lift_mm"])
    for label, coordinates in (
        ("target", (args.x, pick_y, args.z)),
        ("above", (args.x, pick_y + lift, args.z)),
    ):
        angles = calibrated_arm_inverse(*coordinates, arm)
        if angles is None:
            raise RuntimeError(
                "%s pose is outside calibrated firmware limits: %s"
                % (label, coordinates)
            )
        print(
            "%s valid: xyz=(%.1f, %.1f, %.1f) mm "
            "angles=(%.1f, %.1f, %.1f) deg"
            % (label, coordinates[0], coordinates[1], coordinates[2], *angles)
        )

    client = ArmClient(arm)
    try:
        client.open()
        command = "PICK %.1f %.1f %.1f" % (args.x, pick_y, args.z)
        client.execute(command, timeout=float(arm["command_timeout_s"]))
        print("PICK DONE")
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
