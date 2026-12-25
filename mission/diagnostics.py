#!/usr/bin/env python3
"""Consolidated LiDAR scan diagnostics, baseline capture, and audit plotting."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from collections import deque
from typing import List, Optional, Sequence, Tuple

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from mecanum_mission_core import (  # noqa: E402
    DEFAULT_CONFIG_PATH,
    Pose2D,
    RectangleDetector,
    laser_point_to_odom,
    load_mission_config,
    quat_to_yaw,
    wrap_angle,
)


def _require_ros():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    return rospy, Odometry, LaserScan


def _collect_ros_scans(
    node_name: str,
    frames: int,
    timeout_s: float = 12.0,
    need_odom: bool = True,
) -> Tuple[Optional[dict], List[Tuple[float, float, List[float]]]]:
    rospy, Odometry, LaserScan = _require_ros()
    latest_pose = {"value": None}
    scans: deque = deque(maxlen=int(frames))
    last_stamp = {"value": None}

    def odom_callback(message) -> None:
        q = message.pose.pose.orientation
        latest_pose["value"] = {
            "x": message.pose.pose.position.x,
            "y": message.pose.pose.position.y,
            "yaw": quat_to_yaw(q.x, q.y, q.z, q.w),
        }

    def scan_callback(message) -> None:
        stamp = message.header.stamp.to_sec()
        if stamp == last_stamp["value"]:
            return
        last_stamp["value"] = stamp
        scans.append((message.angle_min, message.angle_increment, list(message.ranges)))

    rospy.init_node(node_name, anonymous=True)
    if need_odom:
        rospy.Subscriber("/odom", Odometry, odom_callback, queue_size=20)
    rospy.Subscriber("/scan", LaserScan, scan_callback, queue_size=5)

    deadline = time.monotonic() + timeout_s
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        if len(scans) >= frames and (not need_odom or latest_pose["value"] is not None):
            break
        time.sleep(0.05)

    if len(scans) < frames or (need_odom and latest_pose["value"] is None):
        raise RuntimeError(
            "timed out: pose=%s frames=%d/%d"
            % (latest_pose["value"] is not None, len(scans), frames)
        )
    return latest_pose["value"], list(scans)


def _aggregate_min_ranges(
    scans: Sequence[Tuple[float, float, List[float]]],
) -> Tuple[float, float, List[float]]:
    angle_min, angle_increment, last_ranges = scans[-1]
    aggregate = [float("inf")] * len(last_ranges)
    for _, _, ranges in scans:
        for index, distance in enumerate(ranges):
            if index < len(aggregate) and math.isfinite(distance) and distance < aggregate[index]:
                aggregate[index] = distance
    return angle_min, angle_increment, aggregate


def _make_detector(config: dict) -> RectangleDetector:
    pedestal = config["pedestal"]
    return RectangleDetector(
        float(pedestal["length_m"]),
        float(pedestal["width_m"]),
        float(pedestal["detect_range_min_m"]),
        float(pedestal["detect_range_max_m"]),
    )


def _rotate(x: float, y: float, yaw: float) -> Tuple[float, float]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return c * x - s * y, s * x + c * y


def cmd_scan_diag(args: argparse.Namespace) -> int:
    config = load_mission_config(args.config)
    fixed = config["fixed_pickup"]
    lidar = config["lidar"]
    detector = _make_detector(config)

    _, scans = _collect_ros_scans(
        "live_scan_diag", args.frames, timeout_s=15.0, need_odom=False
    )
    single_frame_hits = []
    forward_offset = float(lidar["forward_offset"])
    for angle_min, angle_increment, ranges in scans:
        frame_candidates = detector.detect_all(ranges, angle_min, angle_increment)
        front_candidates = [
            item
            for item in frame_candidates
            if item.center_x + forward_offset > 0.50 and abs(item.center_y) < 0.20
        ]
        if front_candidates:
            best = min(front_candidates, key=lambda item: item.score)
            single_frame_hits.append(
                (
                    best.center_x + forward_offset,
                    best.center_y,
                    best.rmse,
                    best.span_error,
                    best.point_count,
                )
            )

    angle_min, angle_increment, aggregate = _aggregate_min_ranges(scans)
    candidates = detector.detect_all(aggregate, angle_min, angle_increment)
    print(
        "frames=%d single_frame_front_hits=%d aggregate_candidates=%d"
        % (len(scans), len(single_frame_hits), len(candidates))
    )
    for index, hit in enumerate(single_frame_hits, 1):
        print(
            "single_frame=%d center=(%.3f, %.3f) rmse=%.3f "
            "span_error=%.3f points=%d"
            % (index, hit[0], hit[1], hit[2], hit[3], hit[4])
        )
    for number, item in enumerate(candidates, 1):
        center_x = item.center_x + forward_offset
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
    return 0


def cmd_capture_audit(args: argparse.Namespace) -> int:
    config = load_mission_config(args.config)
    pedestal = config["pedestal"]
    fixed = config["fixed_pickup"]
    lidar = config["lidar"]
    detector = _make_detector(config)

    pose, scans = _collect_ros_scans("capture_scan_audit", args.frames, need_odom=True)
    angle_min, angle_increment, aggregate = _aggregate_min_ranges(scans)

    forward_offset = float(lidar["forward_offset"])
    left_offset = float(lidar["left_offset"])
    points = []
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
        candidates.append(
            {
                "body_x": item.center_x + forward_offset,
                "body_y": item.center_y + left_offset,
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
    pose_2d = Pose2D(pose["x"], pose["y"], pose["yaw"])
    world_x, world_y = laser_point_to_odom(
        pose_2d,
        target["body_x"] - forward_offset,
        target["body_y"] - left_offset,
        lidar,
    )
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
        "lidar": {"forward_offset": forward_offset, "left_offset": left_offset},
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
    return 0


def cmd_capture_fixed_pose(args: argparse.Namespace) -> int:
    config = load_mission_config(args.config)
    pedestal = config["pedestal"]
    lidar = config["lidar"]
    length = float(pedestal["length_m"])
    width = float(pedestal["width_m"])
    forward_offset = float(lidar["forward_offset"])
    left_offset = float(lidar["left_offset"])

    pose, scans = _collect_ros_scans("capture_fixed_pose", args.frames, need_odom=True)
    angle_min, angle_increment, aggregate = _aggregate_min_ranges(scans)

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

    median_x = sorted(point[0] for point in selected)[len(selected) // 2]
    inliers = [point for point in selected if abs(point[0] - median_x) <= 0.025]
    slope = 0.0
    intercept = median_x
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
        raise RuntimeError("unexpected pedestal face width: %.3f m" % observed_span)
    face_y = (ys[0] + ys[-1]) / 2.0
    face_x = slope * face_y + intercept
    face_yaw = wrap_angle(math.atan2(1.0, slope))
    center_x = face_x + math.sin(face_yaw) * width / 2.0
    center_y = face_y - math.cos(face_yaw) * width / 2.0
    residuals = [point[0] - (slope * point[1] + intercept) for point in inliers]
    rmse = math.sqrt(sum(r * r for r in residuals) / len(residuals))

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
        "lidar_offset_body": {"forward_m": forward_offset, "left_m": left_offset},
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
    return 0


def cmd_plot_scan(args: argparse.Namespace) -> int:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rospy, _, LaserScan = _require_ros()
    rospy.init_node("plot_current_scan", anonymous=True)
    msg = rospy.wait_for_message("/scan", LaserScan, timeout=5.0)
    raw = []
    for index, distance in enumerate(msg.ranges):
        angle = msg.angle_min + index * msg.angle_increment
        if not math.isfinite(distance) or not 0.12 <= distance <= args.max_range:
            continue
        forward = distance * math.cos(angle) + args.lidar_forward
        left = distance * math.sin(angle)
        raw.append((index, angle, distance, forward, left))

    clusters = []
    current = []
    max_gap = 3.5 * msg.angle_increment
    for item in raw:
        if not current or (
            item[1] - current[-1][1] <= max_gap and abs(item[2] - current[-1][2]) <= 0.12
        ):
            current.append(item)
        else:
            clusters.append(current)
            current = [item]
    if current:
        clusters.append(current)
    if len(clusters) > 1:
        wrap_gap = clusters[0][0][1] + 2.0 * math.pi - clusters[-1][-1][1]
        if wrap_gap <= max_gap and abs(clusters[0][0][2] - clusters[-1][-1][2]) <= 0.12:
            clusters[0] = clusters[-1] + clusters[0]
            clusters.pop()

    records = []
    for cluster in clusters:
        if len(cluster) < 3:
            continue
        forward = sum(item[3] for item in cluster) / len(cluster)
        left = sum(item[4] for item in cluster) / len(cluster)
        bearing = math.degrees(math.atan2(left, forward))
        records.append((bearing, cluster, forward, left))
    records.sort(key=lambda item: item[0])

    fig, ax = plt.subplots(figsize=(8, 8), dpi=180)
    fig.patch.set_facecolor("white")
    ax.scatter(
        [item[4] for item in raw],
        [item[3] for item in raw],
        s=8,
        c="#b0b0b0",
        label="scan points",
        zorder=2,
    )
    colors = [
        "#0072B2",
        "#D55E00",
        "#009E73",
        "#CC79A7",
        "#E69F00",
        "#56B4E9",
        "#F0E442",
    ]
    for number, (_, cluster, forward, left) in enumerate(records, 1):
        color = colors[(number - 1) % len(colors)]
        ax.scatter(
            [item[4] for item in cluster],
            [item[3] for item in cluster],
            s=24,
            c=color,
            zorder=4,
        )
        ax.annotate(
            "C%d" % number,
            (left, forward),
            xytext=(4, 4),
            textcoords="offset points",
            fontsize=9,
            fontweight="bold",
            color=color,
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec=color, alpha=0.8),
            zorder=6,
        )
    for radius in (0.2, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
        ax.add_patch(
            plt.Circle((0, 0), radius, fill=False, ls="--", lw=0.7, color="#999999", zorder=1)
        )
        ax.text(0.02, radius + 0.02, "%.1fm" % radius, fontsize=7, color="#666666")
    ax.scatter([0], [0], marker="^", s=110, c="black", zorder=7)
    ax.annotate(
        "",
        xy=(0, 0.35),
        xytext=(0, 0),
        arrowprops=dict(arrowstyle="->", lw=2, color="black"),
    )
    ax.text(0.04, 0.27, "forward", fontsize=9)
    ax.set_xlim(-3.0, 3.0)
    ax.set_ylim(-1.0, 3.5)
    ax.set_aspect("equal")
    ax.set_xlabel("LEFT from robot center (m)")
    ax.set_ylabel("FORWARD from robot center (m)")
    ax.set_title("Current LiDAR top-down point cloud (robot frame)")
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(args.png, dpi=180)
    plt.close(fig)

    with open(args.csv, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["angle_rad", "range_m", "forward_m", "left_m"])
        for item in raw:
            writer.writerow(
                ["%.6f" % item[1], "%.6f" % item[2], "%.6f" % item[3], "%.6f" % item[4]]
            )

    print("scan_points", len(raw), "clusters", len(records))
    for number, (bearing, cluster, forward, left) in enumerate(records, 1):
        print(
            "C%d forward=%.3f left=%.3f dist=%.3f bearing=%.1f points=%d"
            % (number, forward, left, math.hypot(forward, left), bearing, len(cluster))
        )
    return 0


def _rectangle_polygon(center_x: float, center_y: float, yaw: float, length: float, width: float):
    import numpy as np

    corners = []
    for x, y in (
        (-length / 2.0, -width / 2.0),
        (length / 2.0, -width / 2.0),
        (length / 2.0, width / 2.0),
        (-length / 2.0, width / 2.0),
    ):
        rx, ry = _rotate(x, y, yaw)
        corners.append((center_x + rx, center_y + ry))
    return np.asarray(corners)


def cmd_plot_audit(args: argparse.Namespace) -> int:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.lines import Line2D
    from matplotlib.patches import Circle

    with open(args.input, "r", encoding="utf-8") as handle:
        data = json.load(handle)

    plt.rcParams["font.sans-serif"] = [
        "SimHei",
        "Microsoft YaHei",
        "Noto Sans CJK SC",
        "DejaVu Sans",
    ]
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["svg.fonttype"] = "none"

    pose = data["pose"]
    yaw = float(pose["yaw"])
    robot = np.asarray([float(pose["x"]), float(pose["y"])])
    lidar_dx, lidar_dy = _rotate(
        float(data["lidar"]["forward_offset"]),
        float(data["lidar"]["left_offset"]),
        yaw,
    )
    lidar = robot + np.asarray([lidar_dx, lidar_dy])

    points_body = np.asarray(data["points_body"], dtype=float)
    c = math.cos(yaw)
    s = math.sin(yaw)
    points_world = np.column_stack(
        (
            robot[0] + c * points_body[:, 0] - s * points_body[:, 1],
            robot[1] + s * points_body[:, 0] + c * points_body[:, 1],
        )
    )

    target = data["target"]
    target_center = np.asarray([float(target["odom_x"]), float(target["odom_y"])])
    target_yaw = float(target["odom_yaw"])
    length = float(data["pedestal"]["length_m"])
    width = float(data["pedestal"]["width_m"])
    rectangle = _rectangle_polygon(
        target_center[0], target_center[1], target_yaw, length, width
    )

    fixed = data["fixed_pickup"]
    fixed_center = np.asarray([float(fixed["x"]), float(fixed["y"])])
    fixed_tolerance = float(fixed["tolerance_m"])

    colors = {
        "scan": "#B8BDC2",
        "robot": "#222222",
        "lidar": "#0072B2",
        "target": "#D55E00",
        "fixed": "#E69F00",
        "dimension": "#555555",
    }

    fig, ax = plt.subplots(figsize=(9.2, 6.7))
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, color="#D9DEE3", linewidth=0.7, alpha=0.9, zorder=0)
    ax.set_axisbelow(True)

    ax.scatter(
        points_world[:, 0],
        points_world[:, 1],
        s=22,
        c=colors["scan"],
        edgecolors="white",
        linewidths=0.35,
        alpha=0.9,
        label="当前雷达点（%d 帧合成）" % int(data.get("frame_count", 20)),
        zorder=2,
    )
    ax.add_patch(
        Circle(
            robot,
            radius=0.20,
            facecolor="#E8ECEF",
            edgecolor=colors["robot"],
            linewidth=1.2,
            linestyle="--",
            alpha=0.65,
            label="底盘参考圆 r=0.20 m",
            zorder=3,
        )
    )
    ax.scatter(
        [robot[0]],
        [robot[1]],
        s=85,
        marker="o",
        c=colors["robot"],
        edgecolors="white",
        linewidths=1.0,
        label="底盘中心（odom 位姿）",
        zorder=7,
    )
    forward = robot + np.asarray(_rotate(0.26, 0.0, yaw))
    ax.annotate(
        "",
        xy=forward,
        xytext=robot,
        arrowprops=dict(arrowstyle="-|>", color=colors["robot"], linewidth=2.0, mutation_scale=14),
        zorder=7,
    )
    ax.text(forward[0] - 0.06, forward[1] + 0.055, "车头", fontsize=8.5, color=colors["robot"], ha="center")

    ax.scatter(
        [lidar[0]],
        [lidar[1]],
        s=105,
        marker="s",
        c=colors["lidar"],
        edgecolors="white",
        linewidths=1.1,
        label="雷达实际位置",
        zorder=8,
    )
    ax.annotate(
        "雷达",
        xy=lidar,
        xytext=(lidar[0] - 0.12, lidar[1] + 0.105),
        fontsize=9,
        color=colors["lidar"],
        arrowprops=dict(arrowstyle="-", color=colors["lidar"], linewidth=0.9),
        zorder=9,
    )

    ax.plot(
        np.r_[rectangle[:, 0], rectangle[0, 0]],
        np.r_[rectangle[:, 1], rectangle[0, 1]],
        color=colors["target"],
        linewidth=2.2,
        zorder=8,
    )
    ax.fill(rectangle[:, 0], rectangle[:, 1], color=colors["target"], alpha=0.18, zorder=5)
    ax.scatter(
        [target_center[0]],
        [target_center[1]],
        s=74,
        marker="o",
        c=colors["target"],
        edgecolors="white",
        linewidths=1.0,
        label="识别高台中心",
        zorder=9,
    )
    ax.scatter(
        [fixed_center[0]],
        [fixed_center[1]],
        s=100,
        marker="D",
        facecolors="white",
        edgecolors=colors["fixed"],
        linewidths=1.8,
        label="配置标定高台中心",
        zorder=9,
    )
    ax.add_patch(
        Circle(
            fixed_center,
            radius=fixed_tolerance,
            fill=False,
            edgecolor=colors["fixed"],
            linewidth=1.1,
            linestyle=":",
            zorder=4,
        )
    )
    ax.plot([lidar[0], target_center[0]], [lidar[1], target_center[1]], color=colors["dimension"], linewidth=1.2, linestyle="--", zorder=4)
    ax.text(
        (lidar[0] + target_center[0]) / 2.0,
        (lidar[1] + target_center[1]) / 2.0 + 0.075,
        "雷达→高台中心 %.3f m" % float(target["range_from_lidar"]),
        fontsize=8.5,
        color=colors["dimension"],
        ha="center",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="none", alpha=0.92),
        zorder=9,
    )
    ax.annotate(
        "",
        xy=target_center,
        xytext=fixed_center,
        arrowprops=dict(
            arrowstyle="<->",
            color=colors["dimension"],
            linewidth=1.0,
            linestyle=(0, (3, 2)),
            connectionstyle="arc3,rad=0.18",
        ),
        zorder=4,
    )

    metrics = (
        "识别结果（%d 帧合成）\n"
        "车体位姿: (%.3f, %.3f, %.1f°)\n"
        "雷达 odom: (%.3f, %.3f) m\n"
        "高台中心/车体: (%.3f, %.3f) m\n"
        "高台中心/odom: (%.3f, %.3f) m\n"
        "矩形方向: %.1f°（odom）\n"
        "有效点数: %d；RMSE: %.2f mm\n"
        "轮廓跨度误差: %.1f mm\n"
        "距配置标定位: %.3f m（容差 %.2f m）"
        % (
            int(data.get("frame_count", 20)),
            robot[0],
            robot[1],
            math.degrees(yaw),
            lidar[0],
            lidar[1],
            float(target["body_x"]),
            float(target["body_y"]),
            target_center[0],
            target_center[1],
            math.degrees(target_yaw),
            int(target["point_count"]),
            float(target["rmse"]) * 1000.0,
            float(target["span_error"]) * 1000.0,
            float(target["fixed_roi_error_m"]),
            fixed_tolerance,
        )
    )
    ax.text(
        0.985,
        0.025,
        metrics,
        transform=ax.transAxes,
        ha="right",
        va="bottom",
        fontsize=7.7,
        linespacing=1.35,
        bbox=dict(
            boxstyle="round,pad=0.55",
            facecolor="white",
            edgecolor="#AEB6BF",
            linewidth=0.8,
            alpha=0.96,
        ),
        zorder=12,
    )

    ax.set_xlim(min(-0.25, robot[0] - 0.24), target_center[0] + 0.22)
    ax.set_ylim(min(-0.50, target_center[1] - 0.18), max(0.52, robot[1] + 0.30))
    ax.set_xlabel("前后方向 X / m（前为正）")
    ax.set_ylabel("左右方向 Y / m（左为正）")
    ax.set_title("当前雷达与高台位置审核（odom 坐标系，等比例）", fontsize=12, pad=12)

    handles, labels = ax.get_legend_handles_labels()
    handles.extend(
        [
            Line2D(
                [0],
                [0],
                marker="o",
                linestyle="none",
                markerfacecolor=colors["target"],
                markeredgecolor="white",
                markersize=7,
                label="识别高台中心",
            ),
            Line2D(
                [0],
                [0],
                marker="D",
                linestyle="none",
                markerfacecolor="white",
                markeredgecolor=colors["fixed"],
                markersize=7,
                label="配置标定高台中心",
            ),
        ]
    )
    unique = {}
    for handle, label in zip(handles, labels):
        unique.setdefault(label, handle)
    ax.legend(
        unique.values(),
        unique.keys(),
        loc="upper left",
        frameon=True,
        facecolor="white",
        framealpha=0.94,
        edgecolor="#D0D5DA",
        fontsize=7.6,
        borderpad=0.6,
        labelspacing=0.45,
    )

    fig.subplots_adjust(left=0.105, right=0.985, bottom=0.105, top=0.925)
    outputs = []
    png_path = args.output_prefix + ".png"
    out_dir = os.path.dirname(os.path.abspath(png_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    fig.savefig(png_path, dpi=300)
    outputs.append(png_path)
    if args.svg:
        svg_path = args.output_prefix + ".svg"
        fig.savefig(svg_path)
        outputs.append(svg_path)
    plt.close(fig)
    print("\n".join(outputs))
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="subcommand", required=True)

    scan_diag = subparsers.add_parser(
        "scan-diag", help="passive multi-frame scan and pedestal fit diagnostic"
    )
    scan_diag.add_argument("--config", default=DEFAULT_CONFIG_PATH)
    scan_diag.add_argument("--frames", type=int, default=15)
    scan_diag.set_defaults(func=cmd_scan_diag)

    capture_audit = subparsers.add_parser(
        "capture-audit", help="capture multi-frame /odom + /scan audit JSON"
    )
    capture_audit.add_argument("--config", default=DEFAULT_CONFIG_PATH)
    capture_audit.add_argument("--frames", type=int, default=20)
    capture_audit.add_argument("--output", default="current_audit.json")
    capture_audit.set_defaults(func=cmd_capture_audit)

    capture_fixed = subparsers.add_parser(
        "capture-fixed-pose", help="capture front-plane baseline pose JSON"
    )
    capture_fixed.add_argument("--config", default=DEFAULT_CONFIG_PATH)
    capture_fixed.add_argument("--frames", type=int, default=24)
    capture_fixed.add_argument("--output", default="fixed_pose.json")
    capture_fixed.add_argument("--min-forward", type=float, default=0.12)
    capture_fixed.add_argument("--max-forward", type=float, default=0.40)
    capture_fixed.add_argument("--max-left", type=float, default=0.16)
    capture_fixed.set_defaults(func=cmd_capture_fixed_pose)

    plot_scan = subparsers.add_parser(
        "plot-scan", help="save current /scan as top-down PNG and CSV"
    )
    plot_scan.add_argument("--png", default="current_scan.png")
    plot_scan.add_argument("--csv", default="current_scan.csv")
    plot_scan.add_argument("--max-range", type=float, default=3.5)
    plot_scan.add_argument("--lidar-forward", type=float, default=0.04)
    plot_scan.set_defaults(func=cmd_plot_scan)

    plot_audit = subparsers.add_parser(
        "plot-audit", help="render equal-aspect audit plot from capture-audit JSON"
    )
    plot_audit.add_argument("--input", required=True)
    plot_audit.add_argument("--output-prefix", default="radar_pedestal_audit")
    plot_audit.add_argument("--svg", action="store_true")
    plot_audit.set_defaults(func=cmd_plot_audit)

    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
