#!/usr/bin/env python3
"""Save the current /scan as CSV and a numbered top-down diagnostic image."""

import argparse
import csv
import math

import rospy
from sensor_msgs.msg import LaserScan


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--png", default="/home/clbrobot/current_scan.png")
    parser.add_argument("--csv", default="/home/clbrobot/current_scan.csv")
    parser.add_argument("--max-range", type=float, default=3.5)
    parser.add_argument("--lidar-forward", type=float, default=0.04)
    args = parser.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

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
        if (
            not current
            or (
                item[1] - current[-1][1] <= max_gap
                and abs(item[2] - current[-1][2]) <= 0.12
            )
        ):
            current.append(item)
        else:
            clusters.append(current)
            current = [item]
    if current:
        clusters.append(current)
    if len(clusters) > 1:
        wrap_gap = clusters[0][0][1] + 2.0 * math.pi - clusters[-1][-1][1]
        if (
            wrap_gap <= max_gap
            and abs(clusters[0][0][2] - clusters[-1][-1][2]) <= 0.12
        ):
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
            bbox=dict(
                boxstyle="round,pad=0.15",
                fc="white",
                ec=color,
                alpha=0.8,
            ),
            zorder=6,
        )
    for radius in (0.2, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
        ax.add_patch(
            plt.Circle(
                (0, 0),
                radius,
                fill=False,
                ls="--",
                lw=0.7,
                color="#999999",
                zorder=1,
            )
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
            % (
                number,
                forward,
                left,
                math.hypot(forward, left),
                bearing,
                len(cluster),
            )
        )


if __name__ == "__main__":
    main()
