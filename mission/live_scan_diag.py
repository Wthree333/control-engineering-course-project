#!/usr/bin/env python3
"""Passive multi-frame scan diagnostic; never publishes robot commands."""

import argparse
import json
import math

import rospy
from sensor_msgs.msg import LaserScan

from mecanum_mission_core import RectangleDetector, wrap_angle


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=15)
    parser.add_argument(
        "--config",
        default="/home/clbrobot/mecanum_mission/mission_config.json",
    )
    args = parser.parse_args()

    with open(args.config, "r", encoding="utf-8") as handle:
        config = json.load(handle)
    pedestal = config["pedestal"]
    fixed = config["fixed_pickup"]
    lidar = config["lidar"]
    detector = RectangleDetector(
        float(pedestal["length_m"]),
        float(pedestal["width_m"]),
        float(pedestal["detect_range_min_m"]),
        float(pedestal["detect_range_max_m"]),
    )

    rospy.init_node("live_scan_diag", anonymous=True)
    aggregate = [float("inf")] * 720
    single_frame_hits = []
    first = rospy.wait_for_message("/scan", LaserScan, timeout=5.0)
    angle_min = first.angle_min
    angle_increment = first.angle_increment
    for _ in range(args.frames):
        message = rospy.wait_for_message("/scan", LaserScan, timeout=3.0)
        frame_candidates = detector.detect_all(
            message.ranges, angle_min, angle_increment
        )
        front_candidates = [
            item
            for item in frame_candidates
            if item.center_x + float(lidar["forward_offset"]) > 0.50
            and abs(item.center_y) < 0.20
        ]
        if front_candidates:
            best = min(front_candidates, key=lambda item: item.score)
            single_frame_hits.append(
                (
                    best.center_x + float(lidar["forward_offset"]),
                    best.center_y,
                    best.rmse,
                    best.span_error,
                    best.point_count,
                )
            )
        for index, distance in enumerate(message.ranges):
            if math.isfinite(distance) and distance < aggregate[index]:
                aggregate[index] = distance

    candidates = detector.detect_all(aggregate, angle_min, angle_increment)
    print(
        "frames=%d single_frame_front_hits=%d aggregate_candidates=%d"
        % (args.frames, len(single_frame_hits), len(candidates))
    )
    for index, hit in enumerate(single_frame_hits, 1):
        print(
            "single_frame=%d center=(%.3f, %.3f) rmse=%.3f "
            "span_error=%.3f points=%d"
            % (index, hit[0], hit[1], hit[2], hit[3], hit[4])
        )
    for number, item in enumerate(candidates, 1):
        center_x = item.center_x + float(lidar["forward_offset"])
        center_y = item.center_y
        roi_error = math.hypot(
            center_x - float(fixed["x"]),
            center_y - float(fixed["y"]),
        )
        print(
            "candidate=%d center=(%.3f, %.3f) yaw=%.1fdeg "
            "rmse=%.3f span_error=%.3f points=%d roi_error=%.3f"
            % (
                number,
                center_x,
                center_y,
                math.degrees(wrap_angle(item.yaw)),
                item.rmse,
                item.span_error,
                item.point_count,
                roi_error,
            )
        )


if __name__ == "__main__":
    main()
