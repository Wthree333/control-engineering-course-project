#!/usr/bin/env python3

import io
import json
import math
import os
import tempfile
import unittest
from contextlib import redirect_stderr

import diagnostics
import mission_node
from keyboard_control import ManualMotionState
from mecanum_mission_core import (
    AStarPlanner,
    HolonomicFollower,
    OccupancyGrid,
    Pose2D,
    RectangleDetector,
    StableRectangleTracker,
    approach_pose_for_pick,
    arm_pick_coordinates,
    calibrated_arm_inverse,
    filter_blocked_cells,
    laser_point_to_odom,
    load_mission_config,
    quat_to_yaw,
    ray_rectangle_distance,
    translation_blocked,
    validate_arm_command,
    wrap_angle,
)


def synthetic_scan(center_x, center_y, yaw, bins=720, background=3.0):
    increment = 2.0 * math.pi / bins
    ranges = []
    for index in range(bins):
        angle = index * increment
        distance = ray_rectangle_distance(
            center_x, center_y, yaw, angle, 0.155, 0.060
        )
        ranges.append(distance if distance is not None else background)
    return ranges, 0.0, increment


class NavigationTests(unittest.TestCase):
    def test_manual_motion_was_pulses_stop_after_timeout(self):
        motion = ManualMotionState(0.5)
        self.assertTrue(motion.press("w", 1.0))
        self.assertEqual(motion.velocity(1.2, 0.10, 0.08), (0.10, 0.0))
        self.assertEqual(motion.velocity(1.6, 0.10, 0.08), (0.0, 0.0))

    def test_manual_motion_supports_strafe_diagonal_and_stop(self):
        motion = ManualMotionState(0.5)
        motion.press("w", 1.0)
        motion.press("a", 1.0)
        self.assertEqual(motion.velocity(1.1, 0.10, 0.08), (0.10, 0.08))
        motion.press(" ", 1.1)
        self.assertEqual(motion.velocity(1.2, 0.10, 0.08), (0.0, 0.0))

    def test_manual_motion_opposite_keys_cancel(self):
        motion = ManualMotionState(0.5)
        for key in ("w", "s", "a", "d"):
            motion.press(key, 1.0)
        self.assertEqual(motion.velocity(1.1, 0.10, 0.08), (0.0, 0.0))

    def test_approach_pose_maps_target_to_calibrated_arm_point(self):
        arm = {
            "mount_forward_m": 0.07,
            "mount_left_m": -0.03,
            "mount_yaw_rad": 0.0,
            "pick_x_mm": -230.0,
            "pick_y_mm": 106.0,
            "pick_z_mm": 0.0,
        }
        destination = Pose2D(1.0, 0.5, 0.0)
        target = (1.55, 0.9)
        approach = approach_pose_for_pick(*target, destination, arm)
        coordinates = arm_pick_coordinates(approach, *target, arm)
        self.assertAlmostEqual(coordinates[0], -230.0, delta=0.01)
        self.assertAlmostEqual(coordinates[1], 106.0, delta=0.01)
        self.assertAlmostEqual(coordinates[2], 0.0, delta=0.01)

    def test_right_25_degree_mount_turns_toward_vehicle_forward_target(self):
        arm = {
            "mount_forward_m": 0.0,
            "mount_left_m": 0.0,
            "mount_yaw_rad": -math.radians(25.0),
            "pick_x_mm": -230.0,
            "pick_y_mm": 72.5,
            "pick_z_mm": 0.0,
        }
        # Cube is 230 mm straight ahead of the vehicle, not of the arm axis.
        coordinates = arm_pick_coordinates(Pose2D(0.0, 0.0, 0.0), 0.230, 0.0, arm)
        self.assertAlmostEqual(coordinates[0], -230.0 * math.cos(math.radians(25.0)), delta=0.02)
        self.assertAlmostEqual(coordinates[2], -230.0 * math.sin(math.radians(25.0)), delta=0.02)

    def test_astar_goes_around_three_barriers(self):
        grid = OccupancyGrid(-0.5, 2.0, -1.0, 1.8, 0.05, 0.16)
        blocked = set()
        for min_x, max_x, min_y, max_y in (
            (0.30, 0.36, -0.50, 0.25),
            (0.60, 0.66, 0.05, 0.80),
            (0.85, 0.91, -0.35, 0.30),
        ):
            for x in range(int((max_x - grid.min_x) / grid.resolution) + 1):
                for y in range(int((max_y - grid.min_y) / grid.resolution) + 1):
                    world_x = grid.min_x + x * grid.resolution
                    world_y = grid.min_y + y * grid.resolution
                    if min_x <= world_x <= max_x and min_y <= world_y <= max_y:
                        blocked.add((x, y))
        planner = AStarPlanner(grid)
        path = planner.plan((0.0, 0.0), (1.0, 0.5), blocked)
        self.assertIsNotNone(path)
        self.assertGreater(len(path), 2)
        for point in path:
            self.assertNotIn(grid.world_to_cell(*point), blocked)

    def test_follower_stops_at_goal(self):
        vx, vy, wz, done = HolonomicFollower.command(
            Pose2D(1.0, 0.5, 0.0),
            [(1.0, 0.5)],
            Pose2D(1.0, 0.5, 0.0),
            0.12,
            0.45,
        )
        self.assertEqual((vx, vy, wz), (0.0, 0.0, 0.0))
        self.assertTrue(done)

    def test_directional_safety_only_checks_motion_sector(self):
        ranges = [3.0] * 360
        ranges[90] = 0.2  # 90 degrees, to the left
        self.assertFalse(
            translation_blocked(ranges, 0.0, math.radians(1.0), 0.1, 0.0, 0.25)
        )
        self.assertTrue(
            translation_blocked(ranges, 0.0, math.radians(1.0), 0.0, 0.1, 0.25)
        )

    def test_follower_can_strafe_and_config_gate_can_disable_it(self):
        pose = Pose2D(0.0, 0.0, 0.0)
        path = [(0.0, 0.0), (0.0, 0.25)]
        goal = Pose2D(0.0, 0.25, math.pi / 2.0)
        _, vy_enabled, _, _ = HolonomicFollower.command(
            pose,
            path,
            goal,
            0.12,
            0.45,
            allow_lateral=True,
        )
        _, vy_disabled, _, _ = HolonomicFollower.command(
            pose,
            path,
            goal,
            0.12,
            0.45,
            allow_lateral=False,
        )
        self.assertGreater(abs(vy_enabled), 0.05)
        self.assertEqual(vy_disabled, 0.0)

    def test_backoff_retains_heading_with_lateral_correction_available(self):
        pose = Pose2D(0.5, 0.2, -2.5)
        goal = Pose2D(
            pose.x - math.cos(pose.yaw) * 0.36,
            pose.y - math.sin(pose.yaw) * 0.36,
            pose.yaw,
        )
        vx, vy, wz, done = HolonomicFollower.command(
            pose,
            [(pose.x, pose.y), (goal.x, goal.y)],
            goal,
            0.05,
            0.20,
            lookahead=0.10,
            goal_tolerance=0.015,
            yaw_tolerance=0.035,
            allow_lateral=True,
            face_motion=False,
        )
        self.assertFalse(done)
        self.assertLess(vx, 0.0)
        self.assertAlmostEqual(vy, 0.0, delta=1e-9)
        self.assertAlmostEqual(wz, 0.0, delta=1e-9)


class ArmConfigurationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config_path = os.path.join(os.path.dirname(__file__), "mission_config.json")
        with open(config_path, "r", encoding="utf-8") as handle:
            cls.config = json.load(handle)

    def test_lateral_motion_and_fixed_pickup_are_configured(self):
        self.assertFalse(self.config["navigation"]["allow_lateral_motion"])
        fixed = self.config["fixed_pickup"]
        self.assertAlmostEqual(fixed["x"], 0.250613, delta=1e-9)
        self.assertAlmostEqual(fixed["y"], -0.033327, delta=1e-9)
        self.assertAlmostEqual(fixed["length_m"], 0.155, delta=1e-9)
        self.assertAlmostEqual(fixed["width_m"], 0.060, delta=1e-9)
        self.assertAlmostEqual(fixed["height_m"], 0.300, delta=1e-9)

    def test_differential_mode_steers_toward_lateral_target_without_strafing(self):
        pose = Pose2D(0.0, 0.0, 0.0)
        path = [(0.0, 0.0), (0.0, 0.12)]
        goal = Pose2D(0.0, 0.12, 0.0)
        vx, vy, wz, done = HolonomicFollower.command(
            pose,
            path,
            goal,
            0.12,
            0.45,
            allow_lateral=False,
        )
        self.assertFalse(done)
        self.assertEqual(vy, 0.0)
        self.assertAlmostEqual(vx, 0.0, delta=1e-9)
        self.assertGreater(wz, 0.2)

    def test_new_arm_pick_and_place_survive_firmware_inverse_and_lift(self):
        arm = self.config["arm"]
        lift = float(arm["calibration"]["pick_lift_mm"])
        commands = (
            ("pick", arm["pick_x_mm"], arm["pick_y_mm"], arm["pick_z_mm"]),
            ("place", arm["place_x_mm"], arm["place_y_mm"], arm["place_z_mm"]),
        )
        for name, x, y, z in commands:
            with self.subTest(name=name, pose="target"):
                self.assertIsNotNone(calibrated_arm_inverse(x, y, z, arm))
            with self.subTest(name=name, pose="above"):
                self.assertIsNotNone(calibrated_arm_inverse(x, y + lift, z, arm))
        self.assertIsNone(calibrated_arm_inverse(-220.0, 300.0, 0.0, arm))


class RectangleDetectorTests(unittest.TestCase):
    def setUp(self):
        self.detector = RectangleDetector(0.155, 0.060)

    def assert_detects(self, center_x, center_y, yaw, tolerance=0.012):
        ranges, angle_min, increment = synthetic_scan(center_x, center_y, yaw)
        result = self.detector.detect(ranges, angle_min, increment)
        self.assertIsNotNone(result)
        self.assertLess(math.hypot(result.center_x - center_x, result.center_y - center_y), tolerance)
        yaw_difference = abs(wrap_angle(result.yaw - yaw))
        yaw_difference = min(yaw_difference, abs(math.pi - yaw_difference))
        self.assertLess(yaw_difference, math.radians(8.0))

    def test_front_oblique_view(self):
        self.assert_detects(1.0, 0.12, math.radians(20.0))

    def test_left_oblique_view(self):
        self.assert_detects(0.85, 0.70, math.radians(155.0))

    def test_far_view(self):
        self.assert_detects(2.2, -0.35, math.radians(75.0), tolerance=0.02)

    def test_stable_tracker_rejects_single_frame(self):
        tracker = StableRectangleTracker(min_samples=5)
        ranges, angle_min, increment = synthetic_scan(1.0, 0.1, 0.3)
        detection = self.detector.detect(ranges, angle_min, increment)
        self.assertIsNotNone(detection)
        for _ in range(4):
            self.assertIsNone(tracker.add(detection))
        result = tracker.add(detection)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result[0], 1.0, delta=0.02)


class StreamlinedHelpersAndCliTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = load_mission_config()

    def test_quat_to_yaw_and_laser_point_to_odom(self):
        yaw = quat_to_yaw(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        self.assertAlmostEqual(yaw, math.pi / 2.0, delta=1e-9)
        ox, oy = laser_point_to_odom(
            Pose2D(1.0, 2.0, math.pi / 2.0),
            0.20,
            0.10,
            {"forward_offset": 0.04, "left_offset": 0.0},
        )
        self.assertAlmostEqual(ox, 0.90, delta=1e-9)
        self.assertAlmostEqual(oy, 2.24, delta=1e-9)

    def test_filter_blocked_cells_respects_start_and_goal_clearances(self):
        grid = OccupancyGrid(-1.0, 2.0, -1.0, 2.0, 0.05, 0.20)
        pose = Pose2D(0.0, 0.0, 0.0)
        goal = Pose2D(1.0, 0.0, 0.0)
        near_start = grid.world_to_cell(0.05, 0.0)
        near_goal = grid.world_to_cell(1.02, 0.0)
        far_cell = grid.world_to_cell(0.50, 0.50)
        kept = filter_blocked_cells(
            grid,
            {near_start, near_goal, far_cell},
            pose,
            start_clearance=0.12,
            goal=goal,
            goal_clearance=0.10,
        )
        self.assertEqual(kept, {far_cell})

    def test_validate_arm_command_checks_bounds_and_lift(self):
        arm = self.config["arm"]
        target_angles, above_angles = validate_arm_command(
            arm["pick_x_mm"], arm["pick_y_mm"], arm["pick_z_mm"], arm
        )
        self.assertEqual(len(target_angles), 3)
        self.assertEqual(len(above_angles), 3)

        with self.assertRaises(ValueError):
            validate_arm_command(-400.0, 96.0, 0.0, arm)
        with self.assertRaises(ValueError):
            validate_arm_command(-230.0, 200.0, 0.0, arm)

    def test_diagnostics_plot_audit_smoke(self):
        audit_json = os.path.join(
            os.path.dirname(__file__), "..", "Test", "current_audit.json"
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            if not os.path.isfile(audit_json):
                audit_json = os.path.join(tmpdir, "sample_audit.json")
                with open(audit_json, "w", encoding="utf-8") as handle:
                    json.dump(
                        {
                            "frame_count": 5,
                            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                            "lidar": {"forward_offset": 0.04, "left_offset": 0.0},
                            "pedestal": {"length_m": 0.155, "width_m": 0.06},
                            "fixed_pickup": {"x": 0.25, "y": -0.03, "tolerance_m": 0.08},
                            "target": {
                                "body_x": 0.25,
                                "body_y": -0.03,
                                "odom_x": 0.25,
                                "odom_y": -0.03,
                                "odom_yaw": 1.57,
                                "point_count": 10,
                                "rmse": 0.001,
                                "span_error": 0.002,
                                "fixed_roi_error_m": 0.0,
                                "range_from_lidar": 0.21,
                            },
                            "points_body": [[0.22, -0.03], [0.22, 0.0]],
                        },
                        handle,
                    )
            prefix = os.path.join(tmpdir, "audit_preview")
            rc = diagnostics.main(
                ["plot-audit", "--input", audit_json, "--output-prefix", prefix]
            )
            self.assertEqual(rc, 0)
            png_path = prefix + ".png"
            self.assertTrue(os.path.isfile(png_path))
            self.assertGreater(os.path.getsize(png_path), 1024)

    def test_mission_node_cli_validation_without_ros(self):
        parser = mission_node.build_parser()
        args = parser.parse_args(["--arm", "pick", "--x", "-220", "--y", "96", "--z", "0"])
        self.assertEqual(args.arm, "pick")
        self.assertEqual((args.x, args.y, args.z), (-220.0, 96.0, 0.0))

        with redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                mission_node.main(["--stage", "a-to-b"])
            with self.assertRaises(SystemExit):
                mission_node.main(["--preview", "--x", "-220"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
