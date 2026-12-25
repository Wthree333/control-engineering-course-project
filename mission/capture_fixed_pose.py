#!/usr/bin/env python3
"""Capture a passive LiDAR-derived fixed robot/pedestal pose baseline."""

import argparse
import json
import math
import time
from collections import deque

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=24)
    parser.add_argument(
        "--config",
        default="/home/clbrobot/mecanum_mission/mission_config.json",
    )
    parser.add_argument(
        "--output",
        default="/home/clbrobot/mecanum_mission/fixed_pose.json",
    )
    parser.add_argument("--min-forward", type=float, default=0.12)
    parser.add_argument("--max-forward", type=float, default=0.40)
    parser.add_argument("--max-left", type=float, default=0.16)
    args = parser.parse_args()

    with open(args.config, "r", encoding="utf-8") as handle:
        config = json.load(handle)
    pedestal = config["pedestal"]
    lidar = config["lidar"]
    length = float(pedestal["length_m"])
    width = float(pedestal["width_m"])
    forward_offset = float(lidar["forward_offset"])
    left_offset = float(lidar["left_offset"])

    latest_pose = {"value": None}
    scans = deque(maxlen=args.frames)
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

    rospy.init_node("capture_fixed_pose", anonymous=True)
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

    body_points = []
    for index, distance in enumerate(aggregate):
        if not math.isfinite(distance):
            continue
        angle = angle_min + index * angle_increment
        body_points.append(
            (
                distance * math.cos(angle) + forward_offset,
                distance * math.sin(angle) + left_offset,
            )
        )

    selected = [
        point
        for point in body_points
        if args.min_forward <= point[0] <= args.max_forward
        and abs(point[1]) <= args.max_left
    ]
    if len(selected) < 12:
        raise RuntimeError("too few close pedestal points: %d" % len(selected))

    # Start with the dominant front plane, then reject points off that plane.
    median_x = sorted(point[0] for point in selected)[len(selected) // 2]
    inliers = [
        point for point in selected if abs(point[0] - median_x) <= 0.025
    ]
    for _ in range(3):
        count = float(len(inliers))
        sum_y = sum(point[1] for point in inliers)
        sum_x = sum(point[0] for point in inliers)
        sum_yy = sum(point[1] * point[1] for point in inliers)
        sum_xy = sum(point[0] * point[1] for point in inliers)
        denominator = count * sum_yy - sum_y * sum_y
        if abs(denominator) < 1e-12:
            raise RuntimeError("degenerate pedestal face fit")
        slope = (count * sum_xy - sum_x * sum_y) / denominator
        intercept = (sum_x - slope * sum_y) / count
        inliers = [
            point
            for point in selected
            if abs(point[0] - (slope * point[1] + intercept)) <= 0.012
        ]

    ys = sorted(point[1] for point in inliers)
    observed_span = ys[-1] - ys[0]
    if not (0.10 <= observed_span <= length + 0.025):
        raise RuntimeError(
            "unexpected pedestal face width: %.3f m" % observed_span
        )
    face_y = (ys[0] + ys[-1]) / 2.0
    face_x = slope * face_y + intercept
    face_yaw = wrap_angle(math.atan2(1.0, slope))
    center_x = face_x + math.sin(face_yaw) * width / 2.0
    center_y = face_y - math.cos(face_yaw) * width / 2.0
    residuals = [
        point[0] - (slope * point[1] + intercept) for point in inliers
    ]
    rmse = math.sqrt(
        sum(residual * residual for residual in residuals) / len(residuals)
    )

    pose = latest_pose["value"]
    c = math.cos(pose["yaw"])
    s = math.sin(pose["yaw"])
    lidar_x = pose["x"] + c * forward_offset - s * left_offset
    lidar_y = pose["y"] + s * forward_offset + c * left_offset
    pedestal_odom_x = pose["x"] + c * center_x - s * center_y
    pedestal_odom_y = pose["y"] + s * center_x + c * center_y
    pedestal_odom_yaw = wrap_angle(pose["yaw"] + face_yaw)

    result = {
        "frame": "odom",
        "captured_unix": time.time(),
        "source_frames": len(scans),
        "robot_pose_odom": pose,
        "robot_position_odom": {"x": pose["x"], "y": pose["y"]},
        "lidar_position_odom": {"x": lidar_x, "y": lidar_y},
        "lidar_offset_body": {
            "forward_m": forward_offset,
            "left_m": left_offset,
        },
        "pedestal_odom": {
            "x": pedestal_odom_x,
            "y": pedestal_odom_y,
            "length_m": length,
            "width_m": width,
            "length_axis_yaw_rad": pedestal_odom_yaw,
        },
        "pedestal_body": {
            "x": center_x,
            "y": center_y,
            "length_axis_yaw_rad": face_yaw,
        },
        "fit": {
            "method": "multi-frame front-plane fit plus known pedestal depth",
            "point_count": len(inliers),
            "observed_face_span_m": observed_span,
            "expected_length_m": length,
            "plane_slope_dx_dy": slope,
            "face_x_at_midpoint_m": face_x,
            "face_y_midpoint_m": face_y,
            "residual_rmse_m": rmse,
            "span_error_m": observed_span - length,
        },
        "points_body": [list(point) for point in inliers],
    }
    with open(args.output, "w", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
