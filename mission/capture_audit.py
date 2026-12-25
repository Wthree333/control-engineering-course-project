#!/usr/bin/env python3
"""Capture a passive multi-frame scan and pedestal fit for visual audit."""

import argparse
import json
import math
import time
from collections import deque

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from mecanum_mission_core import RectangleDetector, wrap_angle


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=20)
    parser.add_argument(
        "--config",
        default="/home/clbrobot/mecanum_mission/mission_config.json",
    )
    parser.add_argument(
        "--output",
        default="/home/clbrobot/mecanum_mission/current_audit.json",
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

    latest_pose = {"value": None}
    scans = deque(maxlen=int(args.frames))
    last_stamp = {"value": None}

    def odom_callback(message):
        q = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        latest_pose["value"] = {
            "x": message.pose.pose.position.x,
            "y": message.pose.pose.position.y,
            "yaw": yaw,
        }

    def scan_callback(message):
        stamp = message.header.stamp.to_sec()
        if stamp == last_stamp["value"]:
            return
        last_stamp["value"] = stamp
        scans.append(
            (
                message.angle_min,
                message.angle_increment,
                list(message.ranges),
            )
        )

    rospy.init_node("capture_scan_audit", anonymous=True)
    rospy.Subscriber("/odom", Odometry, odom_callback, queue_size=20)
    rospy.Subscriber("/scan", LaserScan, scan_callback, queue_size=5)
    deadline = time.monotonic() + 12.0
    while (
        not rospy.is_shutdown()
        and time.monotonic() < deadline
        and (latest_pose["value"] is None or len(scans) < args.frames)
    ):
        time.sleep(0.05)
    if latest_pose["value"] is None or len(scans) < args.frames:
        raise RuntimeError(
            "timed out: pose=%s frames=%d"
            % (latest_pose["value"] is not None, len(scans))
        )

    angle_min, angle_increment, first_ranges = scans[-1]
    aggregate = [float("inf")] * len(first_ranges)
    for _, _, ranges in scans:
        for index, distance in enumerate(ranges):
            if math.isfinite(distance) and distance < aggregate[index]:
                aggregate[index] = distance

    points = []
    forward_offset = float(lidar["forward_offset"])
    left_offset = float(lidar["left_offset"])
    for index, distance in enumerate(aggregate):
        if not math.isfinite(distance):
            continue
        angle = angle_min + index * angle_increment
        points.append(
            [
                distance * math.cos(angle) + forward_offset,
                distance * math.sin(angle) + left_offset,
            ]
        )

    candidates = []
    for item in detector.detect_all(aggregate, angle_min, angle_increment):
        body_x = item.center_x + forward_offset
        body_y = item.center_y + left_offset
        candidates.append(
            {
                "body_x": body_x,
                "body_y": body_y,
                "yaw": item.yaw,
                "rmse": item.rmse,
                "span_error": item.span_error,
                "point_count": item.point_count,
                "score": item.score,
            }
        )
    candidates.sort(key=lambda item: item["score"])
    front = [
        item
        for item in candidates
        if 0.45 <= item["body_x"] <= 2.0 and abs(item["body_y"]) <= 0.35
    ]
    if not front:
        raise RuntimeError("no front pedestal candidate")
    target = front[0]
    pose = latest_pose["value"]
    c = math.cos(pose["yaw"])
    s = math.sin(pose["yaw"])
    world_x = pose["x"] + c * target["body_x"] - s * target["body_y"]
    world_y = pose["y"] + s * target["body_x"] + c * target["body_y"]
    target["odom_x"] = world_x
    target["odom_y"] = world_y
    target["odom_yaw"] = wrap_angle(pose["yaw"] + target["yaw"])
    target["fixed_roi_error_m"] = math.hypot(
        world_x - float(fixed["x"]),
        world_y - float(fixed["y"]),
    )
    target["range_from_lidar"] = math.hypot(
        target["body_x"] - forward_offset,
        target["body_y"] - left_offset,
    )

    result = {
        "frame_count": len(scans),
        "pose": pose,
        "lidar": {
            "forward_offset": forward_offset,
            "left_offset": left_offset,
        },
        "pedestal": {
            "length_m": float(pedestal["length_m"]),
            "width_m": float(pedestal["width_m"]),
        },
        "fixed_pickup": {
            "x": float(fixed["x"]),
            "y": float(fixed["y"]),
            "tolerance_m": float(fixed["scan_position_tolerance_m"]),
        },
        "target": target,
        "candidates": candidates,
        "points_body": points,
    }
    with open(args.output, "w", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
