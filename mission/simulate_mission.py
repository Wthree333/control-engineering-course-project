#!/usr/bin/env python3
"""Offline A -> B -> scan/pick -> retreat -> B -> place simulation.

No ROS, serial port, motor, or servo hardware is accessed.
"""

from __future__ import annotations

import json
import math
import os

from mecanum_mission_core import (
    AStarPlanner,
    HolonomicFollower,
    OccupancyGrid,
    Pose2D,
    RectangleDetector,
    StableRectangleTracker,
    approach_pose_for_pick,
    arm_pick_coordinates,
    body_to_world,
    calibrated_arm_inverse,
    ray_rectangle_distance,
    translation_blocked,
    wrap_angle,
)


def load_config():
    path = os.path.join(os.path.dirname(__file__), "mission_config.json")
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def load_simulation_obstacles(config):
    return tuple(
        (
            float(item["x"]),
            float(item["y"]),
            float(item["length_m"]),
            float(item["width_m"]),
            float(item["yaw"]),
        )
        for item in config["simulation"]["obstacles"]
    )


def validate_arm_workspace(x_mm, y_mm, z_mm, arm_config):
    for axis, value, limits in (
        ("X", x_mm, arm_config["workspace_x_mm"]),
        ("Y", y_mm, arm_config["workspace_y_mm"]),
        ("Z", z_mm, arm_config["workspace_z_mm"]),
    ):
        if not float(limits[0]) <= value <= float(limits[1]):
            raise RuntimeError(
                "simulation: arm %s=%.1f mm is outside %s"
                % (axis, value, limits)
            )


def validate_arm_command(x_mm, y_mm, z_mm, arm_config):
    """Validate the command exactly as PICK/PLACE do, including the lift pose."""
    validate_arm_workspace(x_mm, y_mm, z_mm, arm_config)
    lift = float(arm_config["calibration"]["pick_lift_mm"])
    for label, coords in (
        ("target", (x_mm, y_mm, z_mm)),
        ("above", (x_mm, y_mm + lift, z_mm)),
    ):
        angles = calibrated_arm_inverse(*coords, arm_config)
        if angles is None:
            raise RuntimeError(
                "simulation: calibrated firmware rejects %s=%s"
                % (label, tuple(round(value, 2) for value in coords))
            )
        print(
            "ARM %-6s valid at %s -> A=%.1f B=%.1f C=%.1f deg"
            % (
                label,
                tuple(round(value, 1) for value in coords),
                angles[0],
                angles[1],
                angles[2],
            )
        )


def new_metrics():
    return {
        "max_abs_vy": 0.0,
        "lateral_time_s": 0.0,
        "distance_m": 0.0,
    }


def add_motion_metrics(metrics, vx, vy, dt, previous_pose, pose, allow_lateral):
    if metrics is None:
        return
    if allow_lateral:
        metrics["max_abs_vy"] = max(metrics["max_abs_vy"], abs(vy))
        if abs(vy) >= 0.005:
            metrics["lateral_time_s"] += dt
    metrics["distance_m"] += math.hypot(
        pose.x - previous_pose.x, pose.y - previous_pose.y
    )


def merge_metrics(total, metrics):
    total["max_abs_vy"] = max(total["max_abs_vy"], metrics["max_abs_vy"])
    total["lateral_time_s"] += metrics["lateral_time_s"]
    total["distance_m"] += metrics["distance_m"]


def simulate_scan(
    pose,
    rectangles,
    bins=720,
    background=4.0,
    forward_offset=0.04,
    left_offset=0.0,
):
    increment = 2.0 * math.pi / bins
    sensor_x, sensor_y = body_to_world(pose, forward_offset, left_offset)
    sensor_pose = Pose2D(sensor_x, sensor_y, pose.yaw)
    ranges = []
    for index in range(bins):
        local_angle = index * increment
        nearest = background
        for center_x, center_y, length, width, yaw in rectangles:
            dx = center_x - sensor_pose.x
            dy = center_y - sensor_pose.y
            c = math.cos(sensor_pose.yaw)
            s = math.sin(sensor_pose.yaw)
            local_x = c * dx + s * dy
            local_y = -s * dx + c * dy
            distance = ray_rectangle_distance(
                local_x,
                local_y,
                wrap_angle(yaw - sensor_pose.yaw),
                local_angle,
                length,
                width,
            )
            if distance is not None and 0.12 <= distance < nearest:
                nearest = distance
        ranges.append(nearest)
    return ranges, 0.0, increment


def navigate(
    pose,
    goal,
    config,
    rectangles,
    allow_goal_clearance=0.0,
    max_linear=None,
    max_angular=None,
    goal_tolerance=None,
    yaw_tolerance=None,
    safety_distance=None,
    metrics=None,
):
    nav = config["navigation"]
    allow_lateral = bool(nav.get("allow_lateral_motion", True))
    max_linear = nav["max_linear"] if max_linear is None else max_linear
    max_angular = nav["max_angular"] if max_angular is None else max_angular
    goal_tolerance = (
        nav["goal_tolerance"] if goal_tolerance is None else goal_tolerance
    )
    yaw_tolerance = nav["yaw_tolerance"] if yaw_tolerance is None else yaw_tolerance
    lidar = config["lidar"]
    safety_distance = (
        float(nav["safety_distance"])
        if safety_distance is None
        else float(safety_distance)
    )
    grid = OccupancyGrid(
        nav["map_min_x"],
        nav["map_max_x"],
        nav["map_min_y"],
        nav["map_max_y"],
        nav["resolution"],
        nav["robot_radius"] + nav["safety_margin"],
    )
    planner = AStarPlanner(grid)
    follower = HolonomicFollower()
    dt = 0.10
    path = None

    for _ in range(900):
        ranges, angle_min, increment = simulate_scan(
            pose,
            rectangles,
            forward_offset=float(lidar["forward_offset"]),
            left_offset=float(lidar["left_offset"]),
        )
        blocked = grid.blocked_from_scan(
            pose,
            ranges,
            angle_min,
            increment,
            float(lidar["forward_offset"]),
            float(lidar["scan_range_min"]),
            float(lidar["scan_range_max"]),
        )
        start_clearance = float(nav.get("start_clearance_m", 0.0))
        blocked = {
            cell
            for cell in blocked
            if math.hypot(
                grid.cell_to_world(cell)[0] - pose.x,
                grid.cell_to_world(cell)[1] - pose.y,
            )
            > start_clearance
            and (
                allow_goal_clearance <= 0.0
                or math.hypot(
                    grid.cell_to_world(cell)[0] - goal.x,
                    grid.cell_to_world(cell)[1] - goal.y,
                )
                > allow_goal_clearance
            )
        }
        if path is None:
            path = planner.plan((pose.x, pose.y), (goal.x, goal.y), blocked)
            if path is None:
                raise RuntimeError(
                    "simulation: A* failed at (%.3f, %.3f)" % (pose.x, pose.y)
                )

        vx, vy, wz, done = follower.command(
            pose,
            path,
            goal,
            max_linear,
            max_angular,
            nav["lookahead"],
            goal_tolerance,
            yaw_tolerance,
            allow_lateral=allow_lateral,
        )
        if done:
            return pose
        if translation_blocked(
            ranges,
            angle_min,
            increment,
            vx,
            vy,
            safety_distance,
            math.radians(float(nav["safety_half_angle_deg"])),
        ):
            path = None
            continue

        previous_pose = pose
        c = math.cos(pose.yaw)
        s = math.sin(pose.yaw)
        pose = Pose2D(
            pose.x + (c * vx - s * vy) * dt,
            pose.y + (s * vx + c * vy) * dt,
            wrap_angle(pose.yaw + wz * dt),
        )
        add_motion_metrics(
            metrics, vx, vy, dt, previous_pose, pose, allow_lateral
        )

    raise RuntimeError(
        "simulation: navigation timeout at (%.3f, %.3f, %.1f deg), "
        "goal distance %.3f"
        % (
            pose.x,
            pose.y,
            math.degrees(pose.yaw),
            math.hypot(pose.x - goal.x, pose.y - goal.y),
        )
    )


def move_direct_without_turning(
    pose,
    goal,
    config,
    rectangles,
    max_linear,
    goal_tolerance,
    metrics=None,
):
    """Translate to a known-clear retreat point while retaining arm heading."""
    nav = config["navigation"]
    lidar = config["lidar"]
    allow_lateral = bool(nav.get("allow_lateral_motion", True))
    follower = HolonomicFollower()
    start = Pose2D(pose.x, pose.y, pose.yaw)
    path = [(start.x, start.y), (goal.x, goal.y)]
    dt = 0.10

    for _ in range(500):
        ranges, angle_min, increment = simulate_scan(
            pose,
            rectangles,
            forward_offset=float(lidar["forward_offset"]),
            left_offset=float(lidar["left_offset"]),
        )
        vx, vy, wz, done = follower.command(
            pose,
            path,
            goal,
            max_linear,
            min(0.20, float(nav["max_angular"])),
            min(0.10, float(nav["lookahead"])),
            goal_tolerance,
            0.035,
            allow_lateral=allow_lateral,
            face_motion=False,
        )
        if done:
            return pose
        if translation_blocked(
            ranges,
            angle_min,
            increment,
            vx,
            vy,
            float(nav["safety_distance"]),
            math.radians(float(nav["safety_half_angle_deg"])),
        ):
            raise RuntimeError("simulation: retreat path is blocked")

        previous_pose = pose
        c = math.cos(pose.yaw)
        s = math.sin(pose.yaw)
        pose = Pose2D(
            pose.x + (c * vx - s * vy) * dt,
            pose.y + (s * vx + c * vy) * dt,
            wrap_angle(pose.yaw + wz * dt),
        )
        add_motion_metrics(
            metrics, vx, vy, dt, previous_pose, pose, allow_lateral
        )

    raise RuntimeError("simulation: direct retreat timeout")


def laser_point_to_odom(pose, x, y, config):
    lidar = config["lidar"]
    sensor_x, sensor_y = body_to_world(
        pose,
        float(lidar["forward_offset"]),
        float(lidar["left_offset"]),
    )
    c = math.cos(pose.yaw)
    s = math.sin(pose.yaw)
    return sensor_x + c * x - s * y, sensor_y + s * x + c * y


def scan_for_fixed_pedestal(pose, rectangles, config, label):
    pedestal = config["pedestal"]
    fixed = config["fixed_pickup"]
    detector = RectangleDetector(
        float(pedestal["length_m"]),
        float(pedestal["width_m"]),
        float(pedestal["detect_range_min_m"]),
        float(pedestal["detect_range_max_m"]),
    )
    tracker = StableRectangleTracker(
        window=int(pedestal["tracker_window"]),
        min_samples=int(pedestal["stable_frames"]),
        max_spread=float(pedestal["max_center_spread_m"]),
    )
    tolerance = float(fixed["scan_position_tolerance_m"])
    accepted = 0
    last_error = None

    for _ in range(max(20, int(pedestal["stable_frames"]) * 3)):
        ranges, angle_min, increment = simulate_scan(
            pose,
            rectangles,
            forward_offset=float(config["lidar"]["forward_offset"]),
            left_offset=float(config["lidar"]["left_offset"]),
        )
        detection = None
        for candidate in detector.detect_all(ranges, angle_min, increment):
            odom_x, odom_y = laser_point_to_odom(
                pose, candidate.center_x, candidate.center_y, config
            )
            error = math.hypot(
                odom_x - float(fixed["x"]), odom_y - float(fixed["y"])
            )
            last_error = error
            if error <= tolerance:
                detection = candidate
                break
        if detection is None:
            continue
        accepted += 1
        stable = tracker.add(detection)
        if stable is not None:
            stable_x, stable_y = laser_point_to_odom(pose, stable[0], stable[1], config)
            stable_error = math.hypot(
                stable_x - float(fixed["x"]), stable_y - float(fixed["y"])
            )
            print(
                "%s fixed-pedestal scan: %d/%d stable odom=(%.3f, %.3f) "
                "error=%.3f m"
                % (
                    label,
                    accepted,
                    int(pedestal["stable_frames"]),
                    stable_x,
                    stable_y,
                    stable_error,
                )
            )
            return stable_x, stable_y, stable_error

    if accepted:
        raise RuntimeError(
            "%s fixed-pedestal scan did not stabilize" % label
        )
    raise RuntimeError(
        "%s fixed-pedestal scan did not detect the configured platform "
        "(last ROI error=%s)"
        % (label, "n/a" if last_error is None else "%.3f m" % last_error)
    )


def main():
    config = load_config()
    fixed = config["fixed_pickup"]
    arm = config["arm"]
    nav = config["navigation"]
    allow_lateral = bool(nav.get("allow_lateral_motion", True))
    obstacles = load_simulation_obstacles(config)
    pedestal_rectangle = (
        float(fixed["x"]),
        float(fixed["y"]),
        float(fixed["length_m"]),
        float(fixed["width_m"]),
        0.0,
    )
    scan_rectangles = obstacles + (pedestal_rectangle,)
    all_metrics = new_metrics()

    pose = Pose2D(
        float(config["start"]["x"]),
        float(config["start"]["y"]),
        float(config["start"]["yaw"]),
    )
    destination = Pose2D(
        float(config["destination"]["x"]),
        float(config["destination"]["y"]),
        float(config["destination"]["yaw"]),
    )

    print(
        "CONFIG fixed_pickup=(%.3f, %.3f) pedestal=%.0fx%.0fx%.0f mm "
        "cube=%.0f mm, lateral=%s"
        % (
            float(fixed["x"]),
            float(fixed["y"]),
            float(fixed["length_m"]) * 1000.0,
            float(fixed["width_m"]) * 1000.0,
            float(fixed["height_m"]) * 1000.0,
            float(fixed["cube_side_m"]) * 1000.0,
            "ENABLED" if allow_lateral else "DISABLED",
        )
    )
    print(
        "CONFIG arm mount=(forward %.3f, left %.3f, yaw %.1f deg), "
        "base_height=%.3f m"
        % (
            float(arm["mount_forward_m"]),
            float(arm["mount_left_m"]),
            math.degrees(float(arm["mount_yaw_rad"])),
            float(arm["base_height_m"]),
        )
    )
    print(
        "CONFIG pick=(%.1f, %.1f, %.1f) mm, place=(%.1f, %.1f, %.1f) mm"
        % (
            float(arm["pick_x_mm"]),
            float(arm["pick_y_mm"]),
            float(arm["pick_z_mm"]),
            float(arm["place_x_mm"]),
            float(arm["place_y_mm"]),
            float(arm["place_z_mm"]),
        )
    )

    # Phase 1: A -> B around the three obstacles.
    phase_metrics = new_metrics()
    pose = navigate(
        pose,
        destination,
        config,
        obstacles,
        metrics=phase_metrics,
    )
    print(
        "PHASE 1 A->B passed at (%.3f, %.3f, %.1f deg), "
        "max lateral speed %.3f m/s, lateral %.1f s"
        % (
            pose.x,
            pose.y,
            math.degrees(pose.yaw),
            phase_metrics["max_abs_vy"],
            phase_metrics["lateral_time_s"],
        )
    )
    if math.hypot(pose.x - destination.x, pose.y - destination.y) > 0.05:
        raise RuntimeError("simulation: B tolerance exceeded")
    merge_metrics(all_metrics, phase_metrics)

    # Phase 2: continuously scan at B and confirm the fixed platform in odom.
    detected_x, detected_y, _ = scan_for_fixed_pedestal(
        pose, scan_rectangles, config, "B"
    )
    approach = approach_pose_for_pick(
        detected_x, detected_y, destination, arm
    )
    goal_clearance = float(fixed["approach_goal_clearance_m"])
    print(
        "PHASE 2 approach pose=(%.3f, %.3f, %.1f deg), goal clearance %.3f m"
        % (
            approach.x,
            approach.y,
            math.degrees(approach.yaw),
            goal_clearance,
        )
    )

    # Phase 3: B -> arm approach, scan again, and fine-align.
    phase_metrics = new_metrics()
    pose = navigate(
        pose,
        approach,
        config,
        scan_rectangles,
        allow_goal_clearance=goal_clearance,
        safety_distance=float(fixed["approach_safety_distance_m"]),
        metrics=phase_metrics,
    )
    refined_x, refined_y, _ = scan_for_fixed_pedestal(
        pose, scan_rectangles, config, "approach"
    )
    refined_approach = approach_pose_for_pick(
        refined_x, refined_y, destination, arm
    )
    pose = navigate(
        pose,
        refined_approach,
        config,
        scan_rectangles,
        allow_goal_clearance=goal_clearance,
        max_linear=min(0.05, float(nav["max_linear"])),
        max_angular=min(0.20, float(nav["max_angular"])),
        goal_tolerance=float(fixed["fine_goal_tolerance_m"]),
        yaw_tolerance=0.035,
        safety_distance=float(fixed["approach_safety_distance_m"]),
        metrics=phase_metrics,
    )
    pose = Pose2D(pose.x, pose.y, pose.yaw)
    print(
        "PHASE 3 approach passed at (%.3f, %.3f, %.1f deg), "
        "max lateral speed %.3f m/s"
        % (
            pose.x,
            pose.y,
            math.degrees(pose.yaw),
            phase_metrics["max_abs_vy"],
        )
    )
    if math.hypot(pose.x - refined_approach.x, pose.y - refined_approach.y) > 0.04:
        raise RuntimeError("simulation: approach tolerance exceeded")
    merge_metrics(all_metrics, phase_metrics)

    pick = arm_pick_coordinates(pose, refined_x, refined_y, arm)
    print("PHASE 4 PICK=(%.1f, %.1f, %.1f) mm" % pick)
    validate_arm_command(*pick, arm)
    pick_tolerance = float(fixed["pick_position_tolerance_mm"])
    if math.hypot(
        pick[0] - float(arm["pick_x_mm"]),
        pick[2] - float(arm["pick_z_mm"]),
    ) > pick_tolerance:
        raise RuntimeError("simulation: approach did not map to calibrated pick point")

    # PICK retracts to CARRY_HOME while holding the cube. Back straight out
    # before handing control back to the A* planner.
    retreat_distance = float(fixed["retreat_distance_m"])
    retreat_goal = Pose2D(
        pose.x - math.cos(pose.yaw) * retreat_distance,
        pose.y - math.sin(pose.yaw) * retreat_distance,
        pose.yaw,
    )
    phase_metrics = new_metrics()
    pose = move_direct_without_turning(
        pose,
        retreat_goal,
        config,
        scan_rectangles,
        max_linear=min(0.05, float(nav["max_linear"])),
        goal_tolerance=float(fixed["retreat_tolerance_m"]),
        metrics=phase_metrics,
    )
    pedestal_distance = math.hypot(pose.x - float(fixed["x"]), pose.y - float(fixed["y"]))
    if pedestal_distance <= float(nav["robot_radius"]) + float(nav["safety_margin"]):
        raise RuntimeError("simulation: retreat did not clear pedestal footprint")
    print(
        "PHASE 5 retreat passed at (%.3f, %.3f, %.1f deg), "
        "pedestal center distance %.3f m"
        % (pose.x, pose.y, math.degrees(pose.yaw), pedestal_distance)
    )
    merge_metrics(all_metrics, phase_metrics)

    # Phase 6: return to B.
    phase_metrics = new_metrics()
    pose = navigate(
        pose,
        destination,
        config,
        scan_rectangles,
        max_linear=float(nav["max_linear_return"]),
        max_angular=float(nav["max_angular_return"]),
        goal_tolerance=0.012,
        yaw_tolerance=0.035,
        metrics=phase_metrics,
    )
    print(
        "PHASE 6 return passed at (%.3f, %.3f, %.1f deg), "
        "max lateral speed %.3f m/s, lateral %.1f s"
        % (
            pose.x,
            pose.y,
            math.degrees(pose.yaw),
            phase_metrics["max_abs_vy"],
            phase_metrics["lateral_time_s"],
        )
    )
    merge_metrics(all_metrics, phase_metrics)

    # Phase 7: validate and issue PLACE at B.
    place = (
        float(arm["place_x_mm"]),
        float(arm["place_y_mm"]),
        float(arm["place_z_mm"]),
    )
    print("PHASE 7 PLACE=(%.1f, %.1f, %.1f) mm" % place)
    validate_arm_command(*place, arm)

    print(
        "OFFLINE SIMULATION PASSED: A->B->scan/PICK->retreat->B->PLACE; "
        "distance %.2f m, lateral max %.3f m/s for %.1f s"
        % (
            all_metrics["distance_m"],
            all_metrics["max_abs_vy"],
            all_metrics["lateral_time_s"],
        )
    )


if __name__ == "__main__":
    main()
