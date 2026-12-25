#!/usr/bin/env python3
"""Pure-Python navigation and LiDAR geometry helpers for the Mecanum mission."""

from __future__ import annotations

import heapq
import json
import math
import os
import statistics
from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Sequence, Set, Tuple


Point = Tuple[float, float]
Cell = Tuple[int, int]
DEFAULT_CONFIG_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "mission_config.json"
)


def load_mission_config(config_path: Optional[str] = None) -> dict:
    path = DEFAULT_CONFIG_PATH if config_path is None else config_path
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


def body_to_world(pose: Pose2D, forward: float, left: float) -> Point:
    c = math.cos(pose.yaw)
    s = math.sin(pose.yaw)
    return pose.x + c * forward - s * left, pose.y + s * forward + c * left


def world_to_body(pose: Pose2D, x: float, y: float) -> Point:
    dx = x - pose.x
    dy = y - pose.y
    c = math.cos(pose.yaw)
    s = math.sin(pose.yaw)
    return c * dx + s * dy, -s * dx + c * dy


def rotate_local_vector(forward: float, left: float, angle: float) -> Point:
    c = math.cos(angle)
    s = math.sin(angle)
    return c * forward - s * left, s * forward + c * left


def approach_pose_for_pick(
    target_x: float,
    target_y: float,
    destination: Pose2D,
    arm_config: dict,
) -> Pose2D:
    dx = target_x - destination.x
    dy = target_y - destination.y
    if math.hypot(dx, dy) > 0.08:
        approach_yaw = math.atan2(dy, dx)
    else:
        approach_yaw = destination.yaw

    forward_arm = -float(arm_config["pick_x_mm"]) / 1000.0
    left_arm = -float(arm_config["pick_z_mm"]) / 1000.0
    rotated_forward, rotated_left = rotate_local_vector(
        forward_arm, left_arm, float(arm_config["mount_yaw_rad"])
    )
    relative_forward = float(arm_config["mount_forward_m"]) + rotated_forward
    relative_left = float(arm_config["mount_left_m"]) + rotated_left
    offset_x, offset_y = body_to_world(
        Pose2D(0.0, 0.0, approach_yaw), relative_forward, relative_left
    )
    return Pose2D(target_x - offset_x, target_y - offset_y, approach_yaw)


def arm_pick_coordinates(
    pose: Pose2D,
    target_x: float,
    target_y: float,
    arm_config: dict,
) -> Tuple[float, float, float]:
    forward, left = world_to_body(pose, target_x, target_y)
    forward -= float(arm_config["mount_forward_m"])
    left -= float(arm_config["mount_left_m"])
    forward_arm, left_arm = rotate_local_vector(
        forward, left, -float(arm_config["mount_yaw_rad"])
    )
    return (
        -1000.0 * forward_arm,
        float(arm_config["pick_y_mm"]),
        -1000.0 * left_arm,
    )


def calibrated_arm_inverse(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    arm_config: dict,
) -> Optional[Tuple[float, float, float]]:
    """Mirror the current MC02 firmware inverse kinematics and joint limits.

    Returns calibrated servo-space ``(a, b, c)`` angles, or ``None`` when the
    point is unreachable or violates any mechanical/calibration limit.
    """
    cal = arm_config["calibration"]
    l_bc = 135.0
    l_cd = 145.0
    offset_x = 67.0
    base_y = 65.5
    ang_b0 = 69.0
    ang_c0 = 96.5
    reduce_a = 72.0 / 28.0
    nominal_us_per_deg = 2000.0 / 180.0

    if not all(math.isfinite(value) for value in (x_mm, y_mm, z_mm)):
        return None

    radius = math.hypot(x_mm, z_mm)
    sx = 1.0 if x_mm > 0.0 else (-1.0 if x_mm < 0.0 else 0.0)
    l1 = -sx * radius - offset_x
    l2 = y_mm - base_y
    l3 = math.hypot(l1, l2)
    if (
        l3 > l_bc + l_cd
        or l3 < abs(l_cd - l_bc)
        or l3 < 1e-3
    ):
        return None

    beta = math.degrees(
        math.acos(
            clamp(
                (l_bc * l_bc + l1 * l1 + l2 * l2 - l_cd * l_cd)
                / (2.0 * l_bc * l3),
                -1.0,
                1.0,
            )
        )
    )
    alpha = math.degrees(math.atan2(l2, l1))
    b_deg = 180.0 - ang_b0 - beta - alpha
    c_angle = math.degrees(
        math.acos(
            clamp(
                (l_cd * l_cd + l_bc * l_bc - l1 * l1 - l2 * l2)
                / (2.0 * l_cd * l_bc),
                -1.0,
                1.0,
            )
        )
    )
    a_servo = 90.0 - math.degrees(math.atan2(z_mm, -x_mm)) * reduce_a
    c_servo = ang_c0 - b_deg + c_angle

    a_max_deg = float(cal["a_forward_deg"]) + (
        float(cal["a_max_us"]) - float(cal["a_forward_us"])
    ) / nominal_us_per_deg
    b_min_deg = float(cal["b_vertical_logical_deg"]) + (
        float(cal["b_min_us"]) - float(cal["b_vertical_us"])
    ) * (
        float(cal["b_max_logical_deg"]) - float(cal["b_vertical_logical_deg"])
    ) / (float(cal["b_max_us"]) - float(cal["b_vertical_us"]))
    b_max_deg = float(cal["b_max_logical_deg"])
    c_min_deg = float(cal["c_min_logical_deg"])
    c_max_deg = float(cal["c_max_logical_deg"])

    c_lower = max(140.0 - b_deg, c_min_deg)
    c_upper = min(196.0 - b_deg, 180.0, c_max_deg)
    if not (
        0.0 <= a_servo <= min(180.0, a_max_deg)
        and b_min_deg <= b_deg <= b_max_deg
        and c_lower <= c_servo <= c_upper
    ):
        return None
    return a_servo, b_deg, c_servo


def validate_arm_command(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    arm_config: dict,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Validate workspace bounds and calibrated inverse kinematics at target and lift."""
    for axis, value, limits in (
        ("X", x_mm, arm_config["workspace_x_mm"]),
        ("Y", y_mm, arm_config["workspace_y_mm"]),
        ("Z", z_mm, arm_config["workspace_z_mm"]),
    ):
        if not float(limits[0]) <= value <= float(limits[1]):
            raise ValueError("arm %s=%.1f mm is outside %s" % (axis, value, limits))

    lift = float(arm_config["calibration"]["pick_lift_mm"])
    results = []
    for label, coordinates in (
        ("target", (x_mm, y_mm, z_mm)),
        ("above", (x_mm, y_mm + lift, z_mm)),
    ):
        angles = calibrated_arm_inverse(*coordinates, arm_config)
        if angles is None:
            raise ValueError(
                "arm command rejected by calibrated firmware at %s=%s"
                % (label, tuple(round(value, 2) for value in coordinates))
            )
        results.append(angles)
    return results[0], results[1]


def laser_point_to_odom(
    pose: Pose2D,
    x: float,
    y: float,
    lidar_config: dict,
) -> Point:
    sensor_x, sensor_y = body_to_world(
        pose,
        float(lidar_config["forward_offset"]),
        float(lidar_config["left_offset"]),
    )
    c = math.cos(pose.yaw)
    s = math.sin(pose.yaw)
    return sensor_x + c * x - s * y, sensor_y + s * x + c * y


def scan_points_in_laser(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float = 0.12,
    range_max: float = 5.0,
) -> List[Tuple[float, float, float, float]]:
    points = []
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or distance < range_min or distance > range_max:
            continue
        angle = angle_min + index * angle_increment
        points.append((angle, distance, distance * math.cos(angle), distance * math.sin(angle)))
    return points


def laser_to_odom_points(
    pose: Pose2D,
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    laser_forward_offset: float = 0.04,
    laser_left_offset: float = 0.0,
    range_min: float = 0.12,
    range_max: float = 5.0,
) -> List[Point]:
    sensor_x, sensor_y = body_to_world(pose, laser_forward_offset, laser_left_offset)
    c = math.cos(pose.yaw)
    s = math.sin(pose.yaw)
    result = []
    for _, _, lx, ly in scan_points_in_laser(
        ranges, angle_min, angle_increment, range_min, range_max
    ):
        result.append((sensor_x + c * lx - s * ly, sensor_y + s * lx + c * ly))
    return result


class OccupancyGrid:
    """Rolling obstacle grid rebuilt from the latest scan and inflated for the footprint."""

    def __init__(
        self,
        min_x: float,
        max_x: float,
        min_y: float,
        max_y: float,
        resolution: float,
        footprint_radius: float,
    ) -> None:
        self.min_x = min_x
        self.max_x = max_x
        self.min_y = min_y
        self.max_y = max_y
        self.resolution = resolution
        self.footprint_radius = footprint_radius
        self.width = int(math.ceil((max_x - min_x) / resolution))
        self.height = int(math.ceil((max_y - min_y) / resolution))
        self._inflation_offsets = []
        radius_cells = int(math.ceil(footprint_radius / resolution))
        radius_squared = (footprint_radius / resolution) ** 2
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                if dx * dx + dy * dy <= radius_squared:
                    self._inflation_offsets.append((dx, dy))

    def world_to_cell(self, x: float, y: float) -> Cell:
        return (
            int(math.floor((x - self.min_x) / self.resolution)),
            int(math.floor((y - self.min_y) / self.resolution)),
        )

    def cell_to_world(self, cell: Cell) -> Point:
        return (
            self.min_x + (cell[0] + 0.5) * self.resolution,
            self.min_y + (cell[1] + 0.5) * self.resolution,
        )

    def inside(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def blocked_from_scan(
        self,
        pose: Pose2D,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        laser_forward_offset: float = 0.04,
        range_min: float = 0.12,
        range_max: float = 4.0,
    ) -> Set[Cell]:
        points = laser_to_odom_points(
            pose,
            ranges,
            angle_min,
            angle_increment,
            laser_forward_offset=laser_forward_offset,
            range_min=range_min,
            range_max=range_max,
        )
        hit_cells = {self.world_to_cell(x, y) for x, y in points}
        blocked: Set[Cell] = set()
        for x, y in hit_cells:
            if not self.inside((x, y)):
                continue
            for dx, dy in self._inflation_offsets:
                cell = (x + dx, y + dy)
                if self.inside(cell):
                    blocked.add(cell)
        return blocked


def filter_blocked_cells(
    grid: OccupancyGrid,
    blocked: Set[Cell],
    pose: Pose2D,
    start_clearance: float,
    goal: Optional[Pose2D] = None,
    goal_clearance: float = 0.0,
) -> Set[Cell]:
    """Keep inflated obstacles outside the robot start/goal clearance circles."""
    filtered: Set[Cell] = set()
    for cell in blocked:
        wx, wy = grid.cell_to_world(cell)
        if math.hypot(wx - pose.x, wy - pose.y) <= start_clearance:
            continue
        if goal is not None and goal_clearance > 0.0:
            if math.hypot(wx - goal.x, wy - goal.y) <= goal_clearance:
                continue
        filtered.add(cell)
    return filtered


class AStarPlanner:
    def __init__(self, grid: OccupancyGrid) -> None:
        self.grid = grid

    def plan(self, start: Point, goal: Point, blocked: Set[Cell]) -> Optional[List[Point]]:
        grid = self.grid
        start_cell = grid.world_to_cell(*start)
        goal_cell = grid.world_to_cell(*goal)
        if not grid.inside(start_cell) or not grid.inside(goal_cell):
            return None
        if goal_cell in blocked:
            return None

        open_heap: List[Tuple[float, float, Cell]] = []
        came_from = {}
        cost_so_far = {start_cell: 0.0}
        serial = 0
        heapq.heappush(open_heap, (0.0, 0.0, start_cell))

        neighbors = (
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (-1, -1, math.sqrt(2.0)),
        )

        while open_heap:
            _, _, current = heapq.heappop(open_heap)
            if current == goal_cell:
                path = self._reconstruct(came_from, start_cell, goal_cell, blocked)
                if math.hypot(path[-1][0] - goal[0], path[-1][1] - goal[1]) > 1e-6:
                    path.append(goal)
                return path

            for dx, dy, step_cost in neighbors:
                nxt = (current[0] + dx, current[1] + dy)
                if not grid.inside(nxt) or nxt in blocked:
                    continue
                if dx and dy:
                    # Do not squeeze diagonally between two occupied cardinal cells.
                    if (current[0] + dx, current[1]) in blocked:
                        continue
                    if (current[0], current[1] + dy) in blocked:
                        continue
                new_cost = cost_so_far[current] + step_cost
                if new_cost >= cost_so_far.get(nxt, float("inf")):
                    continue
                cost_so_far[nxt] = new_cost
                heuristic = self._heuristic(nxt, goal_cell)
                came_from[nxt] = current
                serial += 1
                heapq.heappush(open_heap, (new_cost + heuristic, serial, nxt))
        return None

    @staticmethod
    def _heuristic(a: Cell, b: Cell) -> float:
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)

    def _reconstruct(
        self, came_from: dict, start: Cell, goal: Cell, blocked: Set[Cell]
    ) -> List[Point]:
        cells = [goal]
        while cells[-1] != start:
            cells.append(came_from[cells[-1]])
        cells.reverse()
        points = [self.grid.cell_to_world(cell) for cell in cells]
        return self._shortcut(points, blocked)

    def _shortcut(self, points: List[Point], blocked: Set[Cell]) -> List[Point]:
        if len(points) <= 2:
            return points
        result = [points[0]]
        anchor = 0
        while anchor < len(points) - 1:
            farthest = anchor + 1
            for candidate in range(len(points) - 1, anchor + 1, -1):
                if self._segment_is_free(points[anchor], points[candidate], blocked):
                    farthest = candidate
                    break
            result.append(points[farthest])
            anchor = farthest
        return result

    def _segment_is_free(self, a: Point, b: Point, blocked: Set[Cell]) -> bool:
        start = self.grid.world_to_cell(*a)
        end = self.grid.world_to_cell(*b)
        samples = max(abs(end[0] - start[0]), abs(end[1] - start[1]))
        if samples == 0:
            return start not in blocked
        for index in range(samples + 1):
            t = index / samples
            cell = (
                int(round(start[0] + (end[0] - start[0]) * t)),
                int(round(start[1] + (end[1] - start[1]) * t)),
            )
            if cell in blocked:
                return False
        return True


class HolonomicFollower:
    @staticmethod
    def choose_target(pose: Pose2D, path: Sequence[Point], lookahead: float) -> Point:
        if not path:
            return pose.x, pose.y
        if len(path) == 1:
            return path[0]

        best_distance = float("inf")
        best_segment = 0
        best_t = 0.0
        for index in range(len(path) - 1):
            ax, ay = path[index]
            bx, by = path[index + 1]
            dx = bx - ax
            dy = by - ay
            length_squared = dx * dx + dy * dy
            if length_squared < 1e-12:
                t = 0.0
            else:
                t = clamp(
                    ((pose.x - ax) * dx + (pose.y - ay) * dy) / length_squared,
                    0.0,
                    1.0,
                )
            nearest_x = ax + dx * t
            nearest_y = ay + dy * t
            distance = math.hypot(nearest_x - pose.x, nearest_y - pose.y)
            if distance < best_distance:
                best_distance = distance
                best_segment = index
                best_t = t

        remaining = lookahead
        segment = best_segment
        ax, ay = path[segment]
        bx, by = path[segment + 1]
        segment_length = math.hypot(bx - ax, by - ay)
        while segment < len(path) - 1:
            available = segment_length * (1.0 - best_t)
            if remaining <= available and segment_length > 1e-9:
                ratio = best_t + remaining / segment_length
                return ax + (bx - ax) * ratio, ay + (by - ay) * ratio
            remaining -= available
            segment += 1
            if segment >= len(path) - 1:
                return path[-1]
            ax, ay = path[segment]
            bx, by = path[segment + 1]
            segment_length = math.hypot(bx - ax, by - ay)
            best_t = 0.0
        return path[-1]

    @classmethod
    def command(
        cls,
        pose: Pose2D,
        path: Sequence[Point],
        goal: Pose2D,
        max_linear: float,
        max_angular: float,
        lookahead: float = 0.25,
        goal_tolerance: float = 0.03,
        yaw_tolerance: float = 0.06,
        linear_gain: float = 1.5,
        angular_gain: float = 1.8,
        allow_lateral: bool = True,
        face_motion: bool = True,
    ) -> Tuple[float, float, float, bool]:
        goal_distance = math.hypot(goal.x - pose.x, goal.y - pose.y)
        if goal_distance < goal_tolerance:
            vx = 0.0
            vy = 0.0
            desired_yaw = goal.yaw
        else:
            target_x, target_y = cls.choose_target(pose, path, lookahead)
            dx = target_x - pose.x
            dy = target_y - pose.y
            distance = math.hypot(dx, dy)
            speed = 0.0 if distance < 1e-6 else clamp(linear_gain * distance, 0.0, max_linear)
            if not allow_lateral:
                vy = 0.0
                if face_motion:
                    desired_yaw = goal.yaw if distance < 1e-6 else math.atan2(dy, dx)
                    heading_error = wrap_angle(desired_yaw - pose.yaw)
                    vx = (
                        0.0
                        if abs(heading_error) >= math.radians(65.0)
                        else speed * max(0.0, math.cos(heading_error))
                    )
                else:
                    body_dx, _ = world_to_body(pose, target_x, target_y)
                    vx = clamp(linear_gain * body_dx, -max_linear, max_linear)
                    desired_yaw = goal.yaw
            else:
                if distance < 1e-6:
                    world_vx = world_vy = 0.0
                else:
                    world_vx = speed * dx / distance
                    world_vy = speed * dy / distance
                c = math.cos(pose.yaw)
                s = math.sin(pose.yaw)
                vx = c * world_vx + s * world_vy
                vy = -s * world_vx + c * world_vy
                desired_yaw = (
                    goal.yaw
                    if not face_motion or goal_distance < 0.20
                    else math.atan2(dy, dx)
                )

        yaw_error = wrap_angle(desired_yaw - pose.yaw)
        wz = clamp(angular_gain * yaw_error, -max_angular, max_angular)
        done = goal_distance < goal_tolerance and abs(wrap_angle(goal.yaw - pose.yaw)) < yaw_tolerance
        if done:
            vx = vy = wz = 0.0
        return vx, vy, wz, done


def translation_blocked(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    body_vx: float,
    body_vy: float,
    safe_distance: float,
    half_angle_rad: float = math.radians(20.0),
) -> bool:
    speed = math.hypot(body_vx, body_vy)
    if speed < 0.015:
        return False
    movement_angle = math.atan2(body_vy, body_vx)
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or distance >= safe_distance:
            continue
        angle = angle_min + index * angle_increment
        if abs(wrap_angle(angle - movement_angle)) <= half_angle_rad:
            return True
    return False


@dataclass
class RectangleDetection:
    center_x: float
    center_y: float
    yaw: float
    rmse: float
    span_error: float
    point_count: int
    score: float


def ray_rectangle_distance(
    center_x: float,
    center_y: float,
    yaw: float,
    ray_angle: float,
    length: float,
    width: float,
) -> Optional[float]:
    """Distance from the laser origin to a rotated rectangle along a ray."""
    direction_x = math.cos(ray_angle)
    direction_y = math.sin(ray_angle)
    c = math.cos(yaw)
    s = math.sin(yaw)
    # Origin and ray direction in rectangle coordinates.
    origin_u = -center_x * c - center_y * s
    origin_v = center_x * s - center_y * c
    direction_u = direction_x * c + direction_y * s
    direction_v = -direction_x * s + direction_y * c

    t_min = -float("inf")
    t_max = float("inf")
    for origin, direction, half_extent in (
        (origin_u, direction_u, length / 2.0),
        (origin_v, direction_v, width / 2.0),
    ):
        if abs(direction) < 1e-9:
            if origin < -half_extent or origin > half_extent:
                return None
            continue
        first = (-half_extent - origin) / direction
        second = (half_extent - origin) / direction
        near, far = min(first, second), max(first, second)
        t_min = max(t_min, near)
        t_max = min(t_max, far)
        if t_min > t_max:
            return None
    if t_max < 0.0:
        return None
    return t_min if t_min > 0.0 else t_max


class RectangleDetector:
    """Fit the known rectangular pedestal to one scan cluster by ray-model fitting."""

    def __init__(
        self,
        length: float,
        width: float,
        range_min: float = 0.30,
        range_max: float = 3.5,
        radial_jump: float = 0.09,
        max_cluster_span: float = 0.20,
        max_rmse: float = 0.018,
        max_span_error: float = 0.045,
    ) -> None:
        self.length = length
        self.width = width
        self.range_min = range_min
        self.range_max = range_max
        self.radial_jump = radial_jump
        self.max_cluster_span = max_cluster_span
        self.max_rmse = max_rmse
        self.max_span_error = max_span_error

    def detect(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
    ) -> Optional[RectangleDetection]:
        candidates = self.detect_all(ranges, angle_min, angle_increment)
        return candidates[0] if candidates else None

    def detect_all(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
    ) -> List[RectangleDetection]:
        candidates: List[RectangleDetection] = []
        for cluster in self._clusters(ranges, angle_min, angle_increment):
            candidate = self._fit_cluster(cluster)
            if candidate is not None:
                candidates.append(candidate)
        candidates.sort(key=lambda item: item.score)
        return candidates

    def _clusters(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
    ) -> List[List[Tuple[float, float]]]:
        valid = []
        for index, distance in enumerate(ranges):
            if math.isfinite(distance) and self.range_min <= distance <= self.range_max:
                valid.append((angle_min + index * angle_increment, distance))
        if len(valid) < 4:
            return []

        angles = [item[0] for item in valid]
        circular_gaps = [
            ((angles[(i + 1) % len(angles)] - angles[i]) % (2.0 * math.pi))
            for i in range(len(angles))
        ]
        start = (max(range(len(circular_gaps)), key=circular_gaps.__getitem__) + 1) % len(valid)
        ordered = [valid[(start + i) % len(valid)] for i in range(len(valid))]
        for i in range(1, len(ordered)):
            while ordered[i][0] < ordered[i - 1][0]:
                ordered[i] = (ordered[i][0] + 2.0 * math.pi, ordered[i][1])

        max_angle_gap = max(abs(angle_increment) * 6.0, math.radians(3.0))
        clusters: List[List[Tuple[float, float]]] = []
        current = [ordered[0]]
        for item in ordered[1:]:
            previous = current[-1]
            if (
                item[0] - previous[0] > max_angle_gap
                or abs(item[1] - previous[1]) > self.radial_jump
            ):
                clusters.append(current)
                current = [item]
            else:
                current.append(item)
        clusters.append(current)

        result = []
        for cluster in clusters:
            if len(cluster) < 4:
                continue
            points = [
                (distance * math.cos(angle), distance * math.sin(angle))
                for angle, distance in cluster
            ]
            chord = max(
                math.hypot(a[0] - b[0], a[1] - b[1])
                for i, a in enumerate(points)
                for b in points[i + 1 :]
            )
            if 0.045 <= chord <= self.max_cluster_span:
                result.append(cluster)
        return result

    def _fit_cluster(self, samples: Sequence[Tuple[float, float]]) -> Optional[RectangleDetection]:
        mean_x = statistics.mean(distance * math.cos(angle) for angle, distance in samples)
        mean_y = statistics.mean(distance * math.sin(angle) for angle, distance in samples)
        mean_angle = math.atan2(mean_y, mean_x)
        mean_range = statistics.mean(distance for _, distance in samples)
        points = [
            (distance * math.cos(angle), distance * math.sin(angle))
            for angle, distance in samples
        ]

        best_cost = float("inf")
        best_params = (0.0, 0.0, 0.0)
        depth_seeds = (self.width / 2.0, self.length / 2.0)
        for orientation_index in range(18):
            yaw = orientation_index * math.pi / 18.0
            for depth in depth_seeds:
                center_x = math.cos(mean_angle) * (mean_range + depth)
                center_y = math.sin(mean_angle) * (mean_range + depth)
                cost, params = self._coordinate_descent(
                    samples, center_x, center_y, yaw
                )
                if cost < best_cost:
                    best_cost = cost
                    best_params = params

        center_x, center_y, yaw = best_params
        rmse = math.sqrt(best_cost / len(samples))
        tangent_x, tangent_y = -math.sin(mean_angle), math.cos(mean_angle)
        projections = [x * tangent_x + y * tangent_y for x, y in points]
        observed_span = max(projections) - min(projections)
        relative = yaw - mean_angle
        predicted_span = (
            self.length * abs(math.sin(relative))
            + self.width * abs(math.cos(relative))
        )
        span_error = abs(observed_span - predicted_span)
        center_projection = center_x * math.cos(mean_angle) + center_y * math.sin(mean_angle)

        if rmse > self.max_rmse or span_error > self.max_span_error:
            return None
        if not (0.015 <= center_projection - mean_range <= 0.12):
            return None
        return RectangleDetection(
            center_x=center_x,
            center_y=center_y,
            yaw=yaw % math.pi,
            rmse=rmse,
            span_error=span_error,
            point_count=len(samples),
            score=rmse + 0.5 * span_error,
        )

    def _cost(
        self,
        samples: Sequence[Tuple[float, float]],
        center_x: float,
        center_y: float,
        yaw: float,
    ) -> float:
        total = 0.0
        for angle, observed in samples:
            predicted = ray_rectangle_distance(
                center_x, center_y, yaw, angle, self.length, self.width
            )
            if predicted is None:
                residual = observed + 0.5
            else:
                residual = predicted - observed
            total += residual * residual
        return total

    def _coordinate_descent(
        self,
        samples: Sequence[Tuple[float, float]],
        center_x: float,
        center_y: float,
        yaw: float,
    ) -> Tuple[float, Tuple[float, float, float]]:
        best = self._cost(samples, center_x, center_y, yaw)
        steps = (
            (0.030, 0.12),
            (0.015, 0.06),
            (0.0075, 0.03),
            (0.003, 0.015),
            (0.001, 0.0075),
        )
        for xy_step, yaw_step in steps:
            for _ in range(4):
                improved = False
                for dx, dy, dyaw in (
                    (xy_step, 0.0, 0.0),
                    (-xy_step, 0.0, 0.0),
                    (0.0, xy_step, 0.0),
                    (0.0, -xy_step, 0.0),
                    (0.0, 0.0, yaw_step),
                    (0.0, 0.0, -yaw_step),
                ):
                    candidate_x = center_x + dx
                    candidate_y = center_y + dy
                    candidate_yaw = yaw + dyaw
                    cost = self._cost(samples, candidate_x, candidate_y, candidate_yaw)
                    if cost + 1e-12 < best:
                        best = cost
                        center_x, center_y, yaw = candidate_x, candidate_y, candidate_yaw
                        improved = True
                if not improved:
                    break
        return best, (center_x, center_y, yaw)


class StableRectangleTracker:
    def __init__(self, window: int = 9, min_samples: int = 5, max_spread: float = 0.018) -> None:
        self.window = window
        self.min_samples = min_samples
        self.max_spread = max_spread
        self.samples: Deque[Tuple[float, float, float]] = deque(maxlen=window)

    def clear(self) -> None:
        self.samples.clear()

    def add(self, detection: RectangleDetection) -> Optional[Tuple[float, float, float]]:
        self.samples.append((detection.center_x, detection.center_y, detection.yaw))
        if len(self.samples) < self.min_samples:
            return None
        xs = [sample[0] for sample in self.samples]
        ys = [sample[1] for sample in self.samples]
        median_x = statistics.median(xs)
        median_y = statistics.median(ys)
        spread = max(math.hypot(x - median_x, y - median_y) for x, y in zip(xs, ys))
        if spread > self.max_spread:
            # Drop the oldest sample and wait for the next scan.
            return None
        # Rectangle yaw has pi periodicity; fold every sample near the first one.
        base_yaw = self.samples[0][2]
        folded = []
        for _, _, yaw in self.samples:
            delta = wrap_angle(yaw - base_yaw)
            if abs(delta) > math.pi / 2.0:
                delta = delta - math.copysign(math.pi, delta)
            folded.append(base_yaw + delta)
        median_yaw = statistics.median(folded) % math.pi
        return median_x, median_y, median_yaw
