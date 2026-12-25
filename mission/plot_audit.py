#!/usr/bin/env python3
"""Draw an equal-aspect top-down audit plot from capture_audit.py JSON."""

import argparse
import json
import math
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon


SKILL_SCRIPTS = r"C:\Users\lenovo\.codex\skills\math-modeling-skill\tools\figure\scripts"
if SKILL_SCRIPTS not in sys.path:
    sys.path.insert(0, SKILL_SCRIPTS)

from export_figure import export_figure
from setup_style import setup_style
from visual_qa import audit_layout, render_preview


def rotate(x, y, yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)
    return c * x - s * y, s * x + c * y


def rectangle_polygon(center_x, center_y, yaw, length, width):
    corners = []
    for x, y in (
        (-length / 2.0, -width / 2.0),
        (length / 2.0, -width / 2.0),
        (length / 2.0, width / 2.0),
        (-length / 2.0, width / 2.0),
    ):
        rx, ry = rotate(x, y, yaw)
        corners.append((center_x + rx, center_y + ry))
    return np.asarray(corners)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument(
        "--output-prefix",
        default=r"E:\控工课设\Test\radar_pedestal_audit",
    )
    args = parser.parse_args()

    with open(args.input, "r", encoding="utf-8") as handle:
        data = json.load(handle)

    setup_style(
        journal="general",
        lang="zh",
        use_sciplots=False,
        serif_for_zh=False,
        constrained_layout=True,
    )
    plt.rcParams["svg.fonttype"] = "none"
    plt.rcParams["figure.constrained_layout.use"] = False

    pose = data["pose"]
    yaw = float(pose["yaw"])
    robot = np.asarray([float(pose["x"]), float(pose["y"])])
    lidar_local = np.asarray(
        [
            float(data["lidar"]["forward_offset"]),
            float(data["lidar"]["left_offset"]),
        ]
    )
    lidar_dx, lidar_dy = rotate(lidar_local[0], lidar_local[1], yaw)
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
    rectangle = rectangle_polygon(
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
        label="当前雷达点（20 帧合成）",
        zorder=2,
    )

    footprint = Circle(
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
    ax.add_patch(footprint)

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
    forward = robot + np.asarray(rotate(0.26, 0.0, yaw))
    ax.annotate(
        "",
        xy=forward,
        xytext=robot,
        arrowprops=dict(
            arrowstyle="-|>",
            color=colors["robot"],
            linewidth=2.0,
            mutation_scale=14,
        ),
        zorder=7,
    )
    ax.text(
        forward[0] - 0.06,
        forward[1] + 0.055,
        "车头",
        fontsize=8.5,
        color=colors["robot"],
        ha="center",
    )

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
        arrowprops=dict(
            arrowstyle="-",
            color=colors["lidar"],
            linewidth=0.9,
        ),
        zorder=9,
    )

    ax.plot(
        np.r_[rectangle[:, 0], rectangle[0, 0]],
        np.r_[rectangle[:, 1], rectangle[0, 1]],
        color=colors["target"],
        linewidth=2.2,
        zorder=8,
    )
    ax.fill(
        rectangle[:, 0],
        rectangle[:, 1],
        color=colors["target"],
        alpha=0.18,
        zorder=5,
    )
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

    ax.plot(
        [lidar[0], target_center[0]],
        [lidar[1], target_center[1]],
        color=colors["dimension"],
        linewidth=1.2,
        linestyle="--",
        zorder=4,
    )
    ax.text(
        (lidar[0] + target_center[0]) / 2.0,
        (lidar[1] + target_center[1]) / 2.0 + 0.075,
        "雷达→高台中心 %.3f m"
        % float(target["range_from_lidar"]),
        fontsize=8.5,
        color=colors["dimension"],
        ha="center",
        bbox=dict(
            boxstyle="round,pad=0.22",
            facecolor="white",
            edgecolor="none",
            alpha=0.92,
        ),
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
        "识别结果（20 帧合成）\n"
        "车体位姿: (%.3f, %.3f, %.1f°)\n"
        "雷达 odom: (%.3f, %.3f) m\n"
        "高台中心/车体: (%.3f, %.3f) m\n"
        "高台中心/odom: (%.3f, %.3f) m\n"
        "矩形方向: %.1f°（odom）\n"
        "有效点数: %d；RMSE: %.2f mm\n"
        "轮廓跨度误差: %.1f mm\n"
        "距配置标定位: %.3f m（容差 %.2f m）"
        % (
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

    x_low = min(-0.25, robot[0] - 0.24)
    x_high = target_center[0] + 0.22
    y_low = min(-0.50, target_center[1] - 0.18)
    y_high = max(0.52, robot[1] + 0.30)
    ax.set_xlim(x_low, x_high)
    ax.set_ylim(y_low, y_high)
    ax.set_xlabel("前后方向 X / m（前为正）")
    ax.set_ylabel("左右方向 Y / m（左为正）")
    ax.set_title(
        "当前雷达与高台位置审核（odom 坐标系，等比例）",
        fontsize=12,
        pad=12,
    )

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
                label="配置标定中心",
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
    issues = audit_layout(fig)
    if issues:
        for severity, message in issues:
            print("%s: %s" % (severity, message))
    else:
        print("layout_audit: PASS")

    preview = args.output_prefix + "_preview.png"
    render_preview(fig, preview, dpi=140)
    paths = export_figure(
        fig,
        basename=args.output_prefix,
        formats=["png", "svg"],
        size_inches=(9.2, 6.7),
        dpi=300,
        grayscale_preview=True,
    )
    print("\n".join(paths))
    plt.close(fig)


if __name__ == "__main__":
    main()
