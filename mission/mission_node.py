#!/usr/bin/env python3
"""Mecanum mission node: A-to-B navigation, pedestal localization, PICK/PLACE, manual, and arm CLI."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from keyboard_control import (
    KeyboardInput,
    KeyboardInputError,
    ManualMotionState,
)
from mecanum_mission_core import (
    DEFAULT_CONFIG_PATH,
    AStarPlanner,
    HolonomicFollower,
    OccupancyGrid,
    Pose2D,
    RectangleDetector,
    StableRectangleTracker,
    approach_pose_for_pick,
    arm_pick_coordinates,
    filter_blocked_cells,
    laser_point_to_odom,
    load_mission_config,
    quat_to_yaw,
    translation_blocked,
    validate_arm_command,
    wrap_angle,
)

try:
    import serial
except ImportError:
    serial = None


class MissionAbort(RuntimeError):
    pass


def _require_ros():
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    return rospy, Twist, Odometry, LaserScan


def _default_log_info(message: str, *args) -> None:
    print(message % args if args else message)


def _default_log_warn(message: str, *args) -> None:
    text = message % args if args else message
    print("WARN: " + text, file=sys.stderr)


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
    def __init__(
        self,
        config: dict,
        log_info: Optional[Callable[..., None]] = None,
        log_warn: Optional[Callable[..., None]] = None,
    ) -> None:
        self.primary_port = config["port"]
        self.fallback_port = config.get("fallback_port", "/dev/ttyACM0")
        self.baudrate = int(config["baudrate"])
        self.command_timeout = float(config["command_timeout_s"])
        self.log_info = log_info or _default_log_info
        self.log_warn = log_warn or _default_log_warn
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

    def clear_state(self, timeout: float = 3.0) -> None:
        if self.port is None:
            raise MissionAbort("arm serial port is not open")
        self.log_info("arm command: CLEAR")
        self.rx_buffer.clear()
        self.port.write(b"CLEAR\r\n")
        self.wait_for("CLEARED", timeout)

    def execute(self, command: str, timeout: Optional[float] = None) -> None:
        if self.port is None:
            raise MissionAbort("arm serial port is not open")
        self.log_info("arm command: %s", command)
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
            self.log_warn("ignoring unknown arm response: %s", line)
        raise MissionAbort("arm command timeout: %s" % command)


class MissionController:
    def __init__(
        self,
        config: dict,
        execute: bool,
        enable_arm: bool = True,
    ) -> None:
        rospy, Twist, Odometry, LaserScan = _require_ros()
        self._rospy = rospy
        self._Twist = Twist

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
        self.arm = (
            ArmClient(
                config["arm"],
                log_info=rospy.loginfo,
                log_warn=rospy.logwarn,
            )
            if execute and enable_arm
            else None
        )

    def _odom_callback(self, message) -> None:
        q = message.pose.pose.orientation
        snapshot = PoseSnapshot(
            stamp=time.monotonic(),
            pose=Pose2D(
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                quat_to_yaw(q.x, q.y, q.z, q.w),
            ),
        )
        with self.state_lock:
            self.pose_snapshot = snapshot

    def _scan_callback(self, message) -> None:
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
        message = self._Twist()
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

    def _drive_to(
        self,
        goal: Pose2D,
        max_linear: float,
        max_angular: float,
        goal_tolerance: float,
        yaw_tolerance: float,
        goal_clearance: float = 0.0,
        safety_distance: Optional[float] = None,
        direct: bool = False,
    ) -> None:
        nav = self.config["navigation"]
        allow_lateral = bool(nav.get("allow_lateral_motion", True))
        safety_distance = (
            float(nav["safety_distance"])
            if safety_distance is None
            else float(safety_distance)
        )
        stall_timeout = float(nav["stall_timeout"])
        lookahead = (
            min(0.10, float(nav["lookahead"])) if direct else float(nav["lookahead"])
        )
        start = self._pose_snapshot(1.0).pose
        path = [(start.x, start.y), (goal.x, goal.y)] if direct else None
        rate = self._rospy.Rate(float(nav["control_rate"]))
        last_motion_check = time.monotonic()
        motion_check_pose = start
        stall_label = "direct retreat stalled" if direct else "navigation stalled before reaching goal"
        shutdown_label = (
            "ROS shutdown during direct retreat"
            if direct
            else "ROS shutdown during navigation"
        )

        while not self._rospy.is_shutdown():
            pose = self._pose_snapshot(1.0).pose
            scan_snapshot = self._scan_snapshot(1.0)
            now = time.monotonic()

            if path is None:
                blocked = filter_blocked_cells(
                    self.grid,
                    self._blocked_cells(pose, scan_snapshot),
                    pose,
                    float(nav.get("start_clearance_m", 0.0)),
                    goal=goal,
                    goal_clearance=goal_clearance,
                )
                path = self.planner.plan((pose.x, pose.y), (goal.x, goal.y), blocked)
                if path is None:
                    self.publish_velocity()
                    if now - last_motion_check > stall_timeout:
                        raise MissionAbort("no collision-free A* path to goal")
                    rate.sleep()
                    continue

            vx, vy, wz, done = self.follower.command(
                pose,
                path,
                goal,
                max_linear=max_linear,
                max_angular=max_angular,
                lookahead=lookahead,
                goal_tolerance=goal_tolerance,
                yaw_tolerance=yaw_tolerance,
                allow_lateral=allow_lateral,
                face_motion=not direct,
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
                if direct:
                    raise MissionAbort("direct retreat path is blocked")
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
                if not direct:
                    path = None
                continue

            moved = math.hypot(
                pose.x - motion_check_pose.x, pose.y - motion_check_pose.y
            ) + 0.15 * abs(wrap_angle(pose.yaw - motion_check_pose.yaw))
            if moved >= 0.01:
                motion_check_pose = pose
                last_motion_check = now
            elif now - last_motion_check > stall_timeout:
                self.publish_velocity()
                raise MissionAbort(stall_label)
            rate.sleep()

        self.publish_velocity()
        raise MissionAbort(shutdown_label)

    def navigate_to(
        self,
        goal: Pose2D,
        max_linear: float,
        max_angular: float,
        goal_tolerance: Optional[float] = None,
        yaw_tolerance: Optional[float] = None,
        goal_clearance: float = 0.0,
        safety_distance: Optional[float] = None,
    ) -> None:
        nav = self.config["navigation"]
        self._drive_to(
            goal,
            max_linear=max_linear,
            max_angular=max_angular,
            goal_tolerance=(
                float(nav["goal_tolerance"]) if goal_tolerance is None else goal_tolerance
            ),
            yaw_tolerance=(
                float(nav["yaw_tolerance"]) if yaw_tolerance is None else yaw_tolerance
            ),
            goal_clearance=goal_clearance,
            safety_distance=safety_distance,
            direct=False,
        )

    def navigate_direct_to(
        self,
        goal: Pose2D,
        max_linear: float,
        max_angular: float,
        goal_tolerance: float,
        yaw_tolerance: float = 0.035,
        safety_distance: Optional[float] = None,
    ) -> None:
        """Follow one known-clear segment while optionally retaining heading."""
        self._drive_to(
            goal,
            max_linear=max_linear,
            max_angular=max_angular,
            goal_tolerance=goal_tolerance,
            yaw_tolerance=yaw_tolerance,
            safety_distance=safety_distance,
            direct=True,
        )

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
        self._rospy.loginfo(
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
        rate = self._rospy.Rate(20.0)
        self._rospy.loginfo(
            "scanning continuously for fixed %.0f x %.0f mm pedestal near "
            "odom (%.3f, %.3f)",
            float(fixed["length_m"]) * 1000.0,
            float(fixed["width_m"]) * 1000.0,
            expected_x,
            expected_y,
        )
        while not self._rospy.is_shutdown() and time.monotonic() < deadline:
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
                    odom_x, odom_y = laser_point_to_odom(
                        pose, detection.center_x, detection.center_y, self.config["lidar"]
                    )
                    if math.hypot(odom_x - expected_x, odom_y - expected_y) <= position_tolerance:
                        accepted_detection = detection
                        break
                if accepted_detection is not None:
                    stable = tracker.add(accepted_detection)
                    if stable is not None:
                        stable_x, stable_y = laser_point_to_odom(
                            pose, stable[0], stable[1], self.config["lidar"]
                        )
                        stable_error = math.hypot(
                            stable_x - expected_x, stable_y - expected_y
                        )
                        if stable_error <= position_tolerance:
                            odom_yaw = (pose.yaw + stable[2]) % math.pi
                            self._rospy.loginfo(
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

    def pick_coordinates(self, pose: Pose2D, target_x: float, target_y: float) -> tuple:
        arm = self.config["arm"]
        x_mm, y_mm, z_mm = arm_pick_coordinates(pose, target_x, target_y, arm)
        tolerance = float(self.config["fixed_pickup"]["pick_position_tolerance_mm"])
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

    def _validate_arm_command(self, x_mm: float, y_mm: float, z_mm: float) -> None:
        """Reject commands that the calibrated MC02 PICK/PLACE path cannot solve."""
        try:
            validate_arm_command(x_mm, y_mm, z_mm, self.config["arm"])
        except ValueError as exc:
            raise MissionAbort(str(exc)) from exc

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

        self._rospy.loginfo("waiting for /odom and /scan")
        self._pose_snapshot(1.0)
        self._scan_snapshot(1.0)
        try:
            self._rospy.loginfo(
                "A->B stage start A=(%.2f, %.2f) B=(%.2f, %.2f); "
                "arm control DISABLED",
                float(start["x"]),
                float(start["y"]),
                destination.x,
                destination.y,
            )
            self._rospy.loginfo(
                "lateral motion: %s",
                "ENABLED" if bool(nav.get("allow_lateral_motion", True)) else "DISABLED",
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
                raise MissionAbort("A->B stage stopped %.3f m from B" % final_error)
            self._rospy.loginfo(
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

        self._rospy.loginfo("manual arm command: %s; chassis stopped", label)
        try:
            self.arm.execute(command, timeout=float(arm["command_timeout_s"]))
        except MissionAbort as exc:
            self._rospy.logwarn("manual arm %s failed: %s", label, exc)
            return
        self._rospy.loginfo("manual arm %s complete", label)

    def run_manual(self) -> None:
        """Run WASD chassis and J/K/L arm control from an interactive terminal."""
        if self.arm is None:
            raise MissionAbort("manual mode requires arm control")

        manual = self.config.get("manual", {})
        allow_lateral = bool(self.config["navigation"].get("allow_lateral_motion", True))
        forward_speed = float(
            manual.get("forward_speed_mps", self.config["navigation"]["max_linear"])
        )
        lateral_speed = float(
            manual.get("lateral_speed_mps", self.config["navigation"]["max_linear"])
        )
        angular_speed = float(
            manual.get("angular_speed_rps", self.config["navigation"]["max_angular"])
        )
        control_rate = float(manual.get("control_rate_hz", 20.0))
        pulse_timeout = float(manual.get("key_pulse_timeout_s", 0.60))
        if forward_speed < 0.0 or lateral_speed < 0.0 or angular_speed < 0.0:
            raise MissionAbort("manual speeds must not be negative")
        if control_rate <= 0.0:
            raise MissionAbort("manual control rate must be positive")

        motion = ManualMotionState(pulse_timeout)
        period = 1.0 / control_rate
        if allow_lateral:
            self._rospy.loginfo(
                "MANUAL mode (holonomic): W/S forward-back, A/D strafe left-right, "
                "J PICK, K PLACE, L RESET, Space stop, Q quit"
            )
            self._rospy.loginfo(
                "manual chassis speeds: forward %.3f m/s, lateral %.3f m/s",
                forward_speed,
                lateral_speed,
            )
        else:
            self._rospy.loginfo(
                "MANUAL mode (4WD differential): W/S forward-back, A/D turn left-right, "
                "J PICK, K PLACE, L RESET, Space stop, Q quit"
            )
            self._rospy.loginfo(
                "manual chassis speeds: forward %.3f m/s, angular %.3f rad/s",
                forward_speed,
                angular_speed,
            )

        self.arm.open()
        try:
            try:
                with KeyboardInput() as keyboard:
                    self.publish_velocity()
                    while not self._rospy.is_shutdown():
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

                        if allow_lateral:
                            vx, vy = motion.velocity(now, forward_speed, lateral_speed)
                            wz = 0.0
                        else:
                            vx, wz = motion.velocity(now, forward_speed, angular_speed)
                            vy = 0.0
                        self.publish_velocity(vx, vy, wz)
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

        self._rospy.loginfo("waiting for /odom and /scan")
        self._pose_snapshot(1.0)
        self._scan_snapshot(1.0)
        self.arm.open()
        try:
            self._rospy.loginfo(
                "mission start A=(%.2f, %.2f) B=(%.2f, %.2f)",
                float(start["x"]),
                float(start["y"]),
                destination.x,
                destination.y,
            )
            self._rospy.loginfo(
                "lateral motion: %s; fixed pedestal=(%.3f, %.3f) in odom",
                "ENABLED" if bool(nav.get("allow_lateral_motion", True)) else "DISABLED",
                float(fixed["x"]),
                float(fixed["y"]),
            )
            self.navigate_to(
                destination,
                float(nav["max_linear"]),
                float(nav["max_angular"]),
            )

            target_x, target_y, _ = self.locate_pedestal()
            approach = approach_pose_for_pick(
                target_x, target_y, destination, arm
            )
            self._rospy.loginfo(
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
            refined_approach = approach_pose_for_pick(
                refined_target_x, refined_target_y, destination, arm
            )
            self.navigate_to(
                refined_approach,
                min(0.05, float(nav["max_linear"])),
                min(0.20, float(nav["max_angular"])),
                goal_tolerance=fine_goal_tolerance,
                yaw_tolerance=0.015,
                goal_clearance=approach_clearance,
                safety_distance=approach_safety,
            )
            pick_pose = self.stop_robot(0.8)
            pick_x, pick_y, pick_z = self.pick_coordinates(
                pick_pose, refined_target_x, refined_target_y
            )
            self.arm.execute("PICK %.1f %.1f %.1f" % (pick_x, pick_y, pick_z))
            self._rospy.loginfo("PICK completed; gripper remains closed during return")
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
            self.arm.execute("PLACE %.1f %.1f %.1f" % (place_x, place_y, place_z))
            self._rospy.loginfo("mission complete")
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
            candidate_x, candidate_y = laser_point_to_odom(
                pose, candidate.center_x, candidate.center_y, self.config["lidar"]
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
            odom_x, odom_y = laser_point_to_odom(
                pose, detection.center_x, detection.center_y, self.config["lidar"]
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


def _run_arm_cli(config: dict, args: argparse.Namespace) -> int:
    arm = config["arm"]
    action = args.arm
    command = None

    if action in ("pick", "place"):
        prefix = "pick" if action == "pick" else "place"
        x_mm = float(arm["%s_x_mm" % prefix]) if args.x is None else args.x
        y_mm = float(arm["%s_y_mm" % prefix]) if args.y is None else args.y
        z_mm = float(arm["%s_z_mm" % prefix]) if args.z is None else args.z
        try:
            target_angles, above_angles = validate_arm_command(x_mm, y_mm, z_mm, arm)
        except ValueError as exc:
            raise MissionAbort(str(exc)) from exc
        lift = float(arm["calibration"]["pick_lift_mm"])
        for label, coords, angles in (
            ("target", (x_mm, y_mm, z_mm), target_angles),
            ("above", (x_mm, y_mm + lift, z_mm), above_angles),
        ):
            print(
                "%s valid: xyz=(%.1f, %.1f, %.1f) mm "
                "angles=(%.1f, %.1f, %.1f) deg"
                % (label, coords[0], coords[1], coords[2], *angles)
            )
        command = "%s %.1f %.1f %.1f" % (action.upper(), x_mm, y_mm, z_mm)
    elif action == "reset":
        command = "RESET"

    client = ArmClient(arm)
    try:
        client.open()
        if action == "clear":
            client.clear_state()
            print("CLEAR DONE")
        else:
            client.execute(command, timeout=float(arm["command_timeout_s"]))
            print("%s DONE" % action.upper())
    finally:
        client.close()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=DEFAULT_CONFIG_PATH)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true", help="passive plan/detection preview")
    mode.add_argument("--execute", action="store_true", help="enable commands for the selected stage")
    mode.add_argument(
        "--manual",
        action="store_true",
        help="interactive WASD chassis and J/K/L arm control",
    )
    mode.add_argument(
        "--arm",
        choices=("pick", "place", "reset", "clear"),
        help="execute one MC02 arm command without ROS or chassis motion",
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
    parser.add_argument("--x", type=float, default=None, help="override arm X (mm) for --arm pick/place")
    parser.add_argument("--y", type=float, default=None, help="override arm Y (mm) for --arm pick/place")
    parser.add_argument("--z", type=float, default=None, help="override arm Z (mm) for --arm pick/place")
    return parser


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.stage != "full" and not args.execute:
        parser.error("--stage requires --execute")
    if any(value is not None for value in (args.x, args.y, args.z)) and args.arm not in ("pick", "place"):
        parser.error("--x/--y/--z require --arm pick or --arm place")

    config = load_mission_config(args.config)

    if args.arm is not None:
        try:
            return _run_arm_cli(config, args)
        except MissionAbort as exc:
            print("arm aborted: %s" % exc, file=sys.stderr)
            return 2

    rospy, _, _, _ = _require_ros()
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
