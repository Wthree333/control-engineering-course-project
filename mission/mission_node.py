#!/usr/bin/env python3
"""Mecanum staged mission: A-to-B navigation, pedestal localization, PICK, return, and PLACE."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from dataclasses import dataclass

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from keyboard_control import (
    KeyboardInput,
    KeyboardInputError,
    ManualMotionState,
)

try:
    import serial
except ImportError:
    serial = None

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
    clamp,
    translation_blocked,
    world_to_body,
    wrap_angle,
)


class MissionAbort(RuntimeError):
    pass


@dataclass
class ScanSnapshot:
    stamp: float
    angle_min: float
    angle_increment: float
    ranges: list


@dataclass
class PoseSnapshot:
    stamp: float
    pose: Pose2D


class ArmClient:
    def __init__(self, config: dict) -> None:
        self.primary_port = config["port"]
        self.fallback_port = config.get("fallback_port", "/dev/ttyACM0")
        self.baudrate = int(config["baudrate"])
        self.command_timeout = float(config["command_timeout_s"])
        self.port = None
        self.rx_buffer = bytearray()

    def open(self, timeout: float = 5.0) -> None:
        if serial is None:
            raise MissionAbort("pyserial is not installed")
        candidates = [self.primary_port, self.fallback_port]
        last_error = None
        for candidate in candidates:
            if not os.path.exists(candidate):
                continue
            try:
                self.port = serial.Serial(candidate, self.baudrate, timeout=0.05)
                self.port.dtr = True
                self.port.rts = False
                break
            except Exception as exc:  # noqa: BLE001 - surface the real serial error
                last_error = exc
                self.port = None
        if self.port is None:
            raise MissionAbort("cannot open arm serial port: %s" % last_error)
        self.wait_for("READY", timeout)

    def close(self) -> None:
        if self.port is not None:
            try:
                self.port.close()
            finally:
                self.port = None

    def read_line(self, timeout: float):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self.port.read(1)
            if not chunk:
                continue
            self.rx_buffer.extend(chunk)
            if chunk == b"\n":
                raw = bytes(self.rx_buffer)
                self.rx_buffer.clear()
                return raw.decode("ascii", errors="ignore").strip()
        return None

    def wait_for(self, wanted: str, timeout: float) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.read_line(min(0.2, max(0.0, deadline - time.monotonic())))
            if not line:
                continue
            if line == wanted:
                return line
            if line.startswith("ERROR"):
                raise MissionAbort("arm returned %s while waiting for %s" % (line, wanted))
        raise MissionAbort("timeout waiting for arm %s" % wanted)

    def execute(self, command: str, timeout: float = None) -> None:
        if self.port is None:
            raise MissionAbort("arm serial port is not open")
        rospy.loginfo("arm command: %s", command)
        self.rx_buffer.clear()
        self.port.write((command + "\r\n").encode("ascii"))
        deadline = time.monotonic() + (timeout or self.command_timeout)
        started = False
        while time.monotonic() < deadline:
            line = self.read_line(min(0.25, max(0.0, deadline - time.monotonic())))
            if not line or line == "READY":
                continue
            if line == "START":
                started = True
                continue
            if line == "DONE":
                if not started:
                    raise MissionAbort("arm reported DONE without START")
                return
            if line == "ABORT" or line.startswith("ERROR"):
                raise MissionAbort("arm stopped: %s" % line)
            rospy.logwarn("ignoring unknown arm response: %s", line)
        raise MissionAbort("arm command timeout: %s" % command)


class MissionController:
    def __init__(
        self,
        config: dict,
        execute: bool,
        enable_arm: bool = True,
    ) -> None:
        self.config = config
        self.execute = execute
        self.state_lock = threading.Lock()
        self.pose_snapshot = None
        self.scan_snapshot = None
        self.velocity_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self._odom_callback, queue_size=20)
        rospy.Subscriber("/scan", LaserScan, self._scan_callback, queue_size=2)

        nav = config["navigation"]
        self.footprint_radius = float(nav["robot_radius"]) + float(nav["safety_margin"])
        self.grid = OccupancyGrid(
            float(nav["map_min_x"]),
            float(nav["map_max_x"]),
            float(nav["map_min_y"]),
            float(nav["map_max_y"]),
            float(nav["resolution"]),
            self.footprint_radius,
        )
        self.planner = AStarPlanner(self.grid)
        self.follower = HolonomicFollower()
        self.detector = RectangleDetector(
            float(config["pedestal"]["length_m"]),
            float(config["pedestal"]["width_m"]),
            float(config["pedestal"]["detect_range_min_m"]),
            float(config["pedestal"]["detect_range_max_m"]),
        )
        # A-to-B validation explicitly disables the arm: no ArmClient object is
        # created, so the MC02 serial port is never opened.
        self.arm = ArmClient(config["arm"]) if execute and enable_arm else None

    def _odom_callback(self, message: Odometry) -> None:
        q = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        snapshot = PoseSnapshot(
            stamp=time.monotonic(),
            pose=Pose2D(
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                yaw,
            ),
        )
        with self.state_lock:
            self.pose_snapshot = snapshot

    def _scan_callback(self, message: LaserScan) -> None:
        snapshot = ScanSnapshot(
            stamp=time.monotonic(),
            angle_min=message.angle_min,
            angle_increment=message.angle_increment,
            ranges=list(message.ranges),
        )
        with self.state_lock:
            self.scan_snapshot = snapshot

    def _pose_snapshot(self, max_age: float) -> PoseSnapshot:
        with self.state_lock:
            snapshot = self.pose_snapshot
        if snapshot is None or time.monotonic() - snapshot.stamp > max_age:
            raise MissionAbort("odometry is missing or stale")
        return snapshot

    def _scan_snapshot(self, max_age: float) -> ScanSnapshot:
        with self.state_lock:
            snapshot = self.scan_snapshot
        if snapshot is None or time.monotonic() - snapshot.stamp > max_age:
            raise MissionAbort("laser scan /scan is missing or stale")
        return snapshot

    def publish_velocity(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> None:
        if not self.execute:
            return
        message = Twist()
        message.linear.x = vx
        message.linear.y = vy
        message.angular.z = wz
        self.velocity_pub.publish(message)

    def stop_robot(self, settle: float = 0.6) -> Pose2D:
        self.publish_velocity()
        deadline = time.monotonic() + settle
        while time.monotonic() < deadline:
            self.publish_velocity()
            time.sleep(0.05)
        return self._pose_snapshot(1.0).pose

    def _blocked_cells(self, pose: Pose2D, scan: ScanSnapshot):
        lidar = self.config["lidar"]
        return self.grid.blocked_from_scan(
            pose,
            scan.ranges,
            scan.angle_min,
            scan.angle_increment,
            laser_forward_offset=float(lidar["forward_offset"]),
            range_min=float(lidar["scan_range_min"]),
            range_max=float(lidar["scan_range_max"]),
        )

    def navigate_to(
        self,
        goal: Pose2D,
        max_linear: float,
        max_angular: float,
        goal_tolerance: float = None,
        yaw_tolerance: float = None,
        goal_clearance: float = 0.0,
        safety_distance: float = None,
    ) -> None:
        nav = self.config["navigation"]
        lidar = self.config["lidar"]
        allow_lateral = bool(nav.get("allow_lateral_motion", True))
        safety_distance = (
            float(nav["safety_distance"])
            if safety_distance is None
            else float(safety_distance)
        )
        goal_tolerance = (
            float(nav["goal_tolerance"]) if goal_tolerance is None else goal_tolerance
        )
        yaw_tolerance = (
            float(nav["yaw_tolerance"]) if yaw_tolerance is None else yaw_tolerance
        )
        rate = rospy.Rate(float(nav["control_rate"]))
        path = None
        last_motion_check = time.monotonic()
        motion_check_pose = self._pose_snapshot(1.0).pose

        while not rospy.is_shutdown():
            pose_snapshot = self._pose_snapshot(1.0)
            scan_snapshot = self._scan_snapshot(1.0)
            pose = pose_snapshot.pose
            now = time.monotonic()

            if path is None:
                blocked = self._blocked_cells(pose, scan_snapshot)
                start_clearance = float(nav.get("start_clearance_m", 0.0))
                blocked = {
                    cell
                    for cell in blocked
                    if math.hypot(
                        self.grid.cell_to_world(cell)[0] - pose.x,
                        self.grid.cell_to_world(cell)[1] - pose.y,
                    )
                    > start_clearance
                    and (
                        goal_clearance <= 0.0
                        or math.hypot(
                            self.grid.cell_to_world(cell)[0] - goal.x,
                            self.grid.cell_to_world(cell)[1] - goal.y,
                        )
                        > goal_clearance
                    )
                }
                path = self.planner.plan((pose.x, pose.y), (goal.x, goal.y), blocked)
                if path is None:
                    self.publish_velocity()
                    if now - last_motion_check > float(nav["stall_timeout"]):
                        raise MissionAbort("no collision-free A* path to goal")
                    rate.sleep()
                    continue

            vx, vy, wz, done = self.follower.command(
                pose,
                path,
                goal,
                max_linear=max_linear,
                max_angular=max_angular,
                lookahead=float(nav["lookahead"]),
                goal_tolerance=goal_tolerance,
                yaw_tolerance=yaw_tolerance,
                allow_lateral=allow_lateral,
            )
            if translation_blocked(
                scan_snapshot.ranges,
                scan_snapshot.angle_min,
                scan_snapshot.angle_increment,
                vx,
                vy,
                safety_distance,
                math.radians(float(nav["safety_half_angle_deg"])),
            ):
                self.publish_velocity()
                path = None
                rate.sleep()
                continue

            self.publish_velocity(vx, vy, wz)
            if done:
                self.stop_robot()
                final_pose = self._pose_snapshot(1.0).pose
                if (
                    math.hypot(final_pose.x - goal.x, final_pose.y - goal.y)
                    < goal_tolerance * 1.8
                ):
                    return
                path = None
                continue

            elapsed_without_motion = now - last_motion_check
            moved = math.hypot(
                pose.x - motion_check_pose.x, pose.y - motion_check_pose.y
            ) + 0.15 * abs(wrap_angle(pose.yaw - motion_check_pose.yaw))
            if moved >= 0.01:
                motion_check_pose = pose
                last_motion_check = now
            elif elapsed_without_motion > float(nav["stall_timeout"]):
                self.publish_velocity()
                raise MissionAbort("navigation stalled before reaching goal")
            rate.sleep()
        self.publish_velocity()
        raise MissionAbort("ROS shutdown during navigation")

    def navigate_direct_to(
        self,
        goal: Pose2D,
        max_linear: float,
        max_angular: float,
        goal_tolerance: float,
        yaw_tolerance: float = 0.035,
        safety_distance: float = None,
    ) -> None:
        """Follow one known-clear segment while optionally retaining heading."""
        nav = self.config["navigation"]
        allow_lateral = bool(nav.get("allow_lateral_motion", True))
        safety_distance = (
            float(nav["safety_distance"])
            if safety_distance is None
            else float(safety_distance)
        )
        start = self._pose_snapshot(1.0).pose
        path = [(start.x, start.y), (goal.x, goal.y)]
        rate = rospy.Rate(float(nav["control_rate"]))
        last_motion_check = time.monotonic()
        motion_check_pose = start

        while not rospy.is_shutdown():
            pose_snapshot = self._pose_snapshot(1.0)
            scan_snapshot = self._scan_snapshot(1.0)
            pose = pose_snapshot.pose
            now = time.monotonic()
            vx, vy, wz, done = self.follower.command(
                pose,
                path,
                goal,
                max_linear=max_linear,
                max_angular=max_angular,
                lookahead=min(0.10, float(nav["lookahead"])),
                goal_tolerance=goal_tolerance,
                yaw_tolerance=yaw_tolerance,
                allow_lateral=allow_lateral,
                face_motion=False,
            )
            if translation_blocked(
                scan_snapshot.ranges,
                scan_snapshot.angle_min,
                scan_snapshot.angle_increment,
                vx,
                vy,
                safety_distance,
                math.radians(float(nav["safety_half_angle_deg"])),
            ):
                self.publish_velocity()
                raise MissionAbort("direct retreat path is blocked")

            self.publish_velocity(vx, vy, wz)
            if done:
                self.stop_robot()
                final_pose = self._pose_snapshot(1.0).pose
                if math.hypot(final_pose.x - goal.x, final_pose.y - goal.y) < goal_tolerance * 1.8:
                    return
                continue

            elapsed_without_motion = now - last_motion_check
            moved = math.hypot(
                pose.x - motion_check_pose.x, pose.y - motion_check_pose.y
            ) + 0.15 * abs(wrap_angle(pose.yaw - motion_check_pose.yaw))
            if moved >= 0.01:
                motion_check_pose = pose
                last_motion_check = now
            elif elapsed_without_motion > float(nav["stall_timeout"]):
                self.publish_velocity()
                raise MissionAbort("direct retreat stalled")
            rate.sleep()
        self.publish_velocity()
        raise MissionAbort("ROS shutdown during direct retreat")

    def retreat_from_pickup(self) -> None:
        fixed = self.config["fixed_pickup"]
        nav = self.config["navigation"]
        pose = self.stop_robot(0.8)
        distance = float(fixed["retreat_distance_m"])
        goal = Pose2D(
            pose.x - math.cos(pose.yaw) * distance,
            pose.y - math.sin(pose.yaw) * distance,
            pose.yaw,
        )
        rospy.loginfo(
            "retreating straight away from fixed pedestal to (%.3f, %.3f)",
            goal.x,
            goal.y,
        )
        self.navigate_direct_to(
            goal,
            min(0.05, float(nav["max_linear_return"])),
            min(0.20, float(nav["max_angular_return"])),
            goal_tolerance=float(fixed["retreat_tolerance_m"]),
        )

    def _laser_point_to_odom(self, pose: Pose2D, x: float, y: float):
        lidar = self.config["lidar"]
        sensor_x, sensor_y = body_to_world(
            pose,
            float(lidar["forward_offset"]),
            float(lidar["left_offset"]),
        )
        c = math.cos(pose.yaw)
        s = math.sin(pose.yaw)
        return sensor_x + c * x - s * y, sensor_y + s * x + c * y

    def locate_pedestal(self) -> tuple:
        pedestal = self.config["pedestal"]
        fixed = self.config["fixed_pickup"]
        expected_x = float(fixed["x"])
        expected_y = float(fixed["y"])
        position_tolerance = float(fixed["scan_position_tolerance_m"])
        tracker = StableRectangleTracker(
            window=int(pedestal["tracker_window"]),
            min_samples=int(pedestal["stable_frames"]),
            max_spread=float(pedestal["max_center_spread_m"]),
        )
        deadline = time.monotonic() + float(pedestal["scan_timeout_s"])
        last_iteration_stamp = None
        rate = rospy.Rate(20.0)
        rospy.loginfo(
            "scanning continuously for fixed %.0f x %.0f mm pedestal near "
            "odom (%.3f, %.3f)",
            float(fixed["length_m"]) * 1000.0,
            float(fixed["width_m"]) * 1000.0,
            expected_x,
            expected_y,
        )
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            self.publish_velocity()
            scan = self._scan_snapshot(0.8)
            pose = self._pose_snapshot(0.8).pose
            if scan.stamp != last_iteration_stamp:
                last_iteration_stamp = scan.stamp
                detections = self.detector.detect_all(
                    scan.ranges, scan.angle_min, scan.angle_increment
                )
                accepted_detection = None
                for detection in detections:
                    odom_x, odom_y = self._laser_point_to_odom(
                        pose, detection.center_x, detection.center_y
                    )
                    fixed_error = math.hypot(
                        odom_x - expected_x, odom_y - expected_y
                    )
                    if fixed_error <= position_tolerance:
                        accepted_detection = detection
                        break
                if accepted_detection is not None:
                    stable = tracker.add(accepted_detection)
                    if stable is not None:
                        stable_x, stable_y = self._laser_point_to_odom(
                            pose, stable[0], stable[1]
                        )
                        stable_error = math.hypot(
                            stable_x - expected_x, stable_y - expected_y
                        )
                        if stable_error <= position_tolerance:
                            odom_yaw = (pose.yaw + stable[2]) % math.pi
                            rospy.loginfo(
                                "fixed pedestal confirmed at odom (%.3f, %.3f), "
                                "error %.3f m, yaw %.1f deg",
                                stable_x,
                                stable_y,
                                stable_error,
                                math.degrees(odom_yaw),
                            )
                            return stable_x, stable_y, odom_yaw
                        tracker.clear()
            rate.sleep()
        raise MissionAbort(
            "fixed pedestal was not confirmed inside the configured odom ROI"
        )

    def approach_pose_for_pick(self, target_x: float, target_y: float) -> Pose2D:
        destination = self.config["destination"]
        return approach_pose_for_pick(
            target_x,
            target_y,
            Pose2D(
                float(destination["x"]),
                float(destination["y"]),
                float(destination["yaw"]),
            ),
            self.config["arm"],
        )

    def pick_coordinates(self, pose: Pose2D, target_x: float, target_y: float) -> tuple:
        arm = self.config["arm"]
        x_mm, y_mm, z_mm = arm_pick_coordinates(
            pose, target_x, target_y, arm
        )
        tolerance = float(
            self.config["fixed_pickup"]["pick_position_tolerance_mm"]
        )
        alignment_error = math.hypot(
            x_mm - float(arm["pick_x_mm"]),
            z_mm - float(arm["pick_z_mm"]),
        )
        if alignment_error > tolerance:
            raise MissionAbort(
                "fine alignment error %.1f mm exceeds %.1f mm"
                % (alignment_error, tolerance)
            )
        self._validate_arm_command(x_mm, y_mm, z_mm)
        return x_mm, y_mm, z_mm

    def _validate_workspace(self, x_mm: float, y_mm: float, z_mm: float) -> None:
        arm = self.config["arm"]
        for name, value, limits in (
            ("X", x_mm, arm["workspace_x_mm"]),
            ("Y", y_mm, arm["workspace_y_mm"]),
            ("Z", z_mm, arm["workspace_z_mm"]),
        ):
            if not float(limits[0]) <= value <= float(limits[1]):
                raise MissionAbort(
                    "arm %s=%.1f mm is outside %s" % (name, value, limits)
                )

    def _validate_arm_command(self, x_mm: float, y_mm: float, z_mm: float) -> None:
        """Reject commands that the calibrated MC02 PICK/PLACE path cannot solve."""
        self._validate_workspace(x_mm, y_mm, z_mm)
        arm = self.config["arm"]
        lift = float(arm["calibration"]["pick_lift_mm"])
        for label, coordinates in (
            ("target", (x_mm, y_mm, z_mm)),
            ("above", (x_mm, y_mm + lift, z_mm)),
        ):
            if calibrated_arm_inverse(*coordinates, arm) is None:
                raise MissionAbort(
                    "arm command rejected by calibrated firmware at %s=%s"
                    % (label, tuple(round(value, 2) for value in coordinates))
                )

    def _destination_pose(self) -> Pose2D:
        destination = self.config["destination"]
        return Pose2D(
            float(destination["x"]),
            float(destination["y"]),
            float(destination["yaw"]),
        )

    def run_a_to_b(self) -> None:
        """Execute only A -> obstacle avoidance -> B and leave the arm untouched."""
        start = self.config["start"]
        destination = self._destination_pose()
        nav = self.config["navigation"]

        rospy.loginfo("waiting for /odom and /scan")
        self._pose_snapshot(1.0)
        self._scan_snapshot(1.0)
        try:
            rospy.loginfo(
                "A->B stage start A=(%.2f, %.2f) B=(%.2f, %.2f); "
                "arm control DISABLED",
                float(start["x"]),
                float(start["y"]),
                destination.x,
                destination.y,
            )
            rospy.loginfo(
                "lateral motion: %s",
                "ENABLED"
                if bool(nav.get("allow_lateral_motion", True))
                else "DISABLED",
            )
            self.navigate_to(
                destination,
                float(nav["max_linear"]),
                float(nav["max_angular"]),
            )
            final_pose = self.stop_robot(0.8)
            final_error = math.hypot(
                final_pose.x - destination.x,
                final_pose.y - destination.y,
            )
            if final_error > float(nav["goal_tolerance"]) * 1.8:
                raise MissionAbort(
                    "A->B stage stopped %.3f m from B" % final_error
                )
            rospy.loginfo(
                "A->B stage complete at (%.3f, %.3f, %.1f deg); "
                "arm remained disabled",
                final_pose.x,
                final_pose.y,
                math.degrees(final_pose.yaw),
            )
        finally:
            self.publish_velocity()

    def _run_manual_arm_action(self, action: str) -> None:
        arm = self.config["arm"]
        if action == "j":
            x_mm = float(arm["pick_x_mm"])
            y_mm = float(arm["pick_y_mm"])
            z_mm = float(arm["pick_z_mm"])
            self._validate_arm_command(x_mm, y_mm, z_mm)
            command = "PICK %.1f %.1f %.1f" % (x_mm, y_mm, z_mm)
            label = "PICK"
        elif action == "k":
            x_mm = float(arm["place_x_mm"])
            y_mm = float(arm["place_y_mm"])
            z_mm = float(arm["place_z_mm"])
            self._validate_arm_command(x_mm, y_mm, z_mm)
            command = "PLACE %.1f %.1f %.1f" % (x_mm, y_mm, z_mm)
            label = "PLACE"
        elif action == "l":
            command = "RESET"
            label = "RESET"
        else:
            return

        rospy.loginfo("manual arm command: %s; chassis stopped", label)
        try:
            self.arm.execute(
                command, timeout=float(arm["command_timeout_s"])
            )
        except MissionAbort as exc:
            rospy.logwarn("manual arm %s failed: %s", label, exc)
            return
        rospy.loginfo("manual arm %s complete", label)

    def run_manual(self) -> None:
        """Run WASD chassis and J/K/L arm control from an interactive terminal."""
        if self.arm is None:
            raise MissionAbort("manual mode requires arm control")

        manual = self.config.get("manual", {})
        forward_speed = float(
            manual.get(
                "forward_speed_mps",
                self.config["navigation"]["max_linear"],
            )
        )
        lateral_speed = float(
            manual.get(
                "lateral_speed_mps",
                self.config["navigation"]["max_linear"],
            )
        )
        control_rate = float(manual.get("control_rate_hz", 20.0))
        pulse_timeout = float(manual.get("key_pulse_timeout_s", 0.60))
        if forward_speed < 0.0 or lateral_speed < 0.0:
            raise MissionAbort("manual speeds must not be negative")
        if control_rate <= 0.0:
            raise MissionAbort("manual control rate must be positive")

        motion = ManualMotionState(pulse_timeout)
        period = 1.0 / control_rate
        rospy.loginfo(
            "MANUAL mode: W/S forward-back, A/D left-right, "
            "J PICK, K PLACE, L RESET, Space stop, Q quit"
        )
        rospy.loginfo(
            "manual chassis speeds: forward %.3f m/s, lateral %.3f m/s",
            forward_speed,
            lateral_speed,
        )

        self.arm.open()
        try:
            try:
                with KeyboardInput() as keyboard:
                    self.publish_velocity()
                    while not rospy.is_shutdown():
                        loop_started = time.monotonic()
                        keys = keyboard.read(period)
                        now = time.monotonic()
                        arm_action = None
                        quit_requested = False

                        for char in keys:
                            key = char.lower()
                            if key == "q":
                                quit_requested = True
                            elif key in ("j", "k", "l"):
                                # Process at most one edge-triggered arm command
                                # from a buffered terminal repeat batch.
                                arm_action = key
                            else:
                                motion.press(key, now)

                        if quit_requested:
                            break
                        if arm_action is not None:
                            motion.clear()
                            self.publish_velocity()
                            keyboard.drain()
                            self._run_manual_arm_action(arm_action)
                            keyboard.drain()
                            self.publish_velocity()
                            continue

                        vx, vy = motion.velocity(
                            now, forward_speed, lateral_speed
                        )
                        self.publish_velocity(vx, vy)
                        remaining = period - (time.monotonic() - loop_started)
                        if remaining > 0.0:
                            time.sleep(remaining)
            except KeyboardInputError as exc:
                raise MissionAbort(str(exc))
        finally:
            self.publish_velocity()
            self.arm.close()

    def run_mission(self) -> None:
        if self.arm is None:
            raise MissionAbort("full mission requires arm control")
        start = self.config["start"]
        destination = self._destination_pose()
        nav = self.config["navigation"]
        arm = self.config["arm"]
        fixed = self.config["fixed_pickup"]
        approach_clearance = float(fixed["approach_goal_clearance_m"])
        approach_safety = float(fixed["approach_safety_distance_m"])
        fine_goal_tolerance = float(fixed["fine_goal_tolerance_m"])

        rospy.loginfo("waiting for /odom and /scan")
        self._pose_snapshot(1.0)
        self._scan_snapshot(1.0)
        self.arm.open()
        try:
            rospy.loginfo(
                "mission start A=(%.2f, %.2f) B=(%.2f, %.2f)",
                float(start["x"]),
                float(start["y"]),
                destination.x,
                destination.y,
            )
            rospy.loginfo(
                "lateral motion: %s; fixed pedestal=(%.3f, %.3f) in odom",
                "ENABLED"
                if bool(nav.get("allow_lateral_motion", True))
                else "DISABLED",
                float(fixed["x"]),
                float(fixed["y"]),
            )
            self.navigate_to(
                destination,
                float(nav["max_linear"]),
                float(nav["max_angular"]),
            )

            target_x, target_y, _ = self.locate_pedestal()
            approach = self.approach_pose_for_pick(target_x, target_y)
            rospy.loginfo(
                "fixed pedestal approach pose=(%.3f, %.3f, %.1f deg)",
                approach.x,
                approach.y,
                math.degrees(approach.yaw),
            )
            self.navigate_to(
                approach,
                float(nav["max_linear"]),
                float(nav["max_angular"]),
                goal_clearance=approach_clearance,
                safety_distance=approach_safety,
            )

            # Fine-position to the calibrated arm point before handing over control.
            refined_target_x, refined_target_y, _ = self.locate_pedestal()
            refined_approach = self.approach_pose_for_pick(
                refined_target_x, refined_target_y
            )
            self.navigate_to(
                refined_approach,
                min(0.05, float(nav["max_linear"])),
                min(0.20, float(nav["max_angular"])),
                goal_tolerance=fine_goal_tolerance,
                yaw_tolerance=0.035,
                goal_clearance=approach_clearance,
                safety_distance=approach_safety,
            )
            pick_pose = self.stop_robot(0.8)
            pick_x, pick_y, pick_z = self.pick_coordinates(
                pick_pose, refined_target_x, refined_target_y
            )
            self.arm.execute(
                "PICK %.1f %.1f %.1f" % (pick_x, pick_y, pick_z)
            )
            rospy.loginfo("PICK completed; gripper remains closed during return")
            self.retreat_from_pickup()

            self.navigate_to(
                destination,
                float(nav["max_linear_return"]),
                float(nav["max_angular_return"]),
                goal_tolerance=0.012,
                yaw_tolerance=0.035,
            )
            self.stop_robot(0.8)
            place_x = float(arm["place_x_mm"])
            place_y = float(arm["place_y_mm"])
            place_z = float(arm["place_z_mm"])
            self._validate_arm_command(place_x, place_y, place_z)
            self.arm.execute(
                "PLACE %.1f %.1f %.1f" % (place_x, place_y, place_z)
            )
            rospy.loginfo("mission complete")
        finally:
            self.publish_velocity()
            self.arm.close()

    def preview(self) -> dict:
        pose = self._pose_snapshot(1.0).pose
        scan = self._scan_snapshot(1.0)
        blocked = self._blocked_cells(pose, scan)
        destination = self.config["destination"]
        goal = (float(destination["x"]), float(destination["y"]))
        path = self.planner.plan((pose.x, pose.y), goal, blocked)
        detections = self.detector.detect_all(
            scan.ranges, scan.angle_min, scan.angle_increment
        )
        fixed = self.config["fixed_pickup"]
        detection = detections[0] if detections else None
        fixed_detection = None
        fixed_error = None
        for candidate in detections:
            candidate_x, candidate_y = self._laser_point_to_odom(
                pose, candidate.center_x, candidate.center_y
            )
            error = math.hypot(
                candidate_x - float(fixed["x"]),
                candidate_y - float(fixed["y"]),
            )
            if error <= float(fixed["scan_position_tolerance_m"]):
                fixed_detection = candidate
                fixed_error = error
                break
        if fixed_detection is not None:
            detection = fixed_detection
        result = {
            "pose": {"x": pose.x, "y": pose.y, "yaw": pose.yaw},
            "blocked_cells": len(blocked),
            "path_found": path is not None,
            "path_points": len(path) if path else 0,
            "pedestal": None,
        }
        if detection is not None:
            odom_x, odom_y = self._laser_point_to_odom(
                pose, detection.center_x, detection.center_y
            )
            result["pedestal"] = {
                "odom_x": odom_x,
                "odom_y": odom_y,
                "rmse": detection.rmse,
                "span_error": detection.span_error,
                "points": detection.point_count,
                "fixed_roi_match": fixed_detection is not None,
                "fixed_error_m": fixed_error,
            }
        return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config",
        default=os.path.join(os.path.dirname(__file__), "mission_config.json"),
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true", help="passive plan/detection preview")
    mode.add_argument("--execute", action="store_true", help="enable commands for the selected stage")
    mode.add_argument(
        "--manual",
        action="store_true",
        help="interactive WASD chassis and J/K/L arm control",
    )
    parser.add_argument(
        "--stage",
        choices=("full", "a-to-b"),
        default="full",
        help=(
            "execution stage with --execute: 'a-to-b' only navigates to B "
            "without opening the arm; 'full' runs the entire mission"
        ),
    )
    args = parser.parse_args()
    if args.stage != "full" and not args.execute:
        parser.error("--stage requires --execute")
    if args.manual and args.stage != "full":
        parser.error("--manual cannot be combined with another --stage")

    with open(args.config, "r", encoding="utf-8") as handle:
        config = json.load(handle)

    rospy.init_node("mecanum_mission", anonymous=False)
    controller = MissionController(
        config,
        execute=bool(args.execute or args.manual),
        enable_arm=(args.manual or args.stage == "full"),
    )

    try:
        if args.manual:
            controller.run_manual()
            return 0
        if not args.execute:
            rospy.loginfo("PREVIEW mode: /cmd_vel and the arm will not be commanded")
            # Wait briefly for passive topic data before printing a plan.
            deadline = time.monotonic() + 5.0
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                with controller.state_lock:
                    ready = (
                        controller.pose_snapshot is not None
                        and controller.scan_snapshot is not None
                    )
                if ready:
                    break
                time.sleep(0.05)
            print(json.dumps(controller.preview(), ensure_ascii=False, indent=2))
            return 0
        if args.stage == "a-to-b":
            controller.run_a_to_b()
        else:
            controller.run_mission()
        return 0
    except MissionAbort as exc:
        controller.publish_velocity()
        rospy.logerr("mission aborted: %s", exc)
        return 2
    except KeyboardInterrupt:
        controller.publish_velocity()
        rospy.loginfo("operation interrupted; robot stopped")
        return 0
    except Exception:
        controller.publish_velocity()
        raise


if __name__ == "__main__":
    sys.exit(main())
