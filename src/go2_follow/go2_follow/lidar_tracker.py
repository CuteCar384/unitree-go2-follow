"""Lidar follow tracker ported from jie_deamon (6-robot/jie_deamon)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Tuple

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


FOLLOW_DIST = 0.65
TARGET_RADIUS = 0.3
LINEAR_SCALE_FACTOR = 0.45
ANGULAR_SCALE_FACTOR = 0.8
LINEAR_Y_SCALE_FACTOR = 0.8
RECTANGLE_WIDTH = 0.35

MAX_LINEAR_SPEED = 0.45
MAX_ANGULAR_SPEED = 0.8

# 靠近停止：以目标区域最近点为准，避免质心偏远导致继续前冲
STOP_FORWARD_DIST = 0.55
DIST_DEADBAND = 0.08
APPROACH_SLOW_START = 1.0

APF_INFLUENCE_DIST = 0.35
APF_REPULSE_GAIN = 0.015
APF_EMERGENCY_DIST = 0.45
APF_SLOWDOWN_DIST = 0.65

ROBOT_FRAME_FRONT = 0.15
ROBOT_FRAME_BACK = 0.35
ROBOT_FRAME_LEFT = 0.15
ROBOT_FRAME_RIGHT = 0.15


@dataclass
class FollowState:
    active: bool = True
    moving_enabled: bool = False
    target_x: float = FOLLOW_DIST
    target_y: float = 0.0
    cached_points: List[Tuple[float, float]] = field(default_factory=list)


class LidarTracker:
    """Process LaserScan and compute follow velocity with APF obstacle avoidance."""

    def __init__(self, state: FollowState):
        self.state = state

    def process_scan(self, scan: LaserScan) -> Twist:
        cmd = Twist()
        if not self.state.active or not scan.ranges:
            return cmd

        target_x = self.state.target_x
        target_y = self.state.target_y

        centroid_x = 0.0
        centroid_y = 0.0
        points_in_target = 0
        closest_follow_dist = 999.0

        target_vec_len = math.hypot(target_x, target_y)
        left_y_min = -RECTANGLE_WIDTH / 2.0
        right_y_min = RECTANGLE_WIDTH / 2.0

        repulse_x = 0.0
        repulse_y = 0.0
        min_obstacle_dist = 999.0
        points: List[Tuple[float, float]] = []

        for i, raw_range in enumerate(scan.ranges):
            if math.isinf(raw_range) or math.isnan(raw_range):
                continue

            angle = scan.angle_min + i * scan.angle_increment
            # GO2 /scan in base_link: +X forward, +Y left (REP-103).
            # jie_deamon used negated cos/sin for a different lidar driver.
            point_x = raw_range * math.cos(angle)
            point_y = raw_range * math.sin(angle)
            dist_to_robot = math.hypot(point_x, point_y)

            in_robot_frame = (
                -ROBOT_FRAME_BACK < point_x < ROBOT_FRAME_FRONT
                and -ROBOT_FRAME_RIGHT < point_y < ROBOT_FRAME_LEFT
            )

            if not in_robot_frame and dist_to_robot < min_obstacle_dist:
                min_obstacle_dist = dist_to_robot

            if (
                not in_robot_frame
                and dist_to_robot < APF_INFLUENCE_DIST
                and point_x > -0.1
            ):
                force = (
                    APF_REPULSE_GAIN
                    * (1.0 / dist_to_robot - 1.0 / APF_INFLUENCE_DIST)
                    / (dist_to_robot * dist_to_robot)
                )
                repulse_x -= force * point_x / dist_to_robot
                repulse_y -= force * point_y / dist_to_robot

            if in_robot_frame:
                continue

            points.append((point_x, point_y))

            dist_to_target = math.hypot(point_x - target_x, point_y - target_y)
            if dist_to_target < TARGET_RADIUS:
                centroid_x += point_x
                centroid_y += point_y
                points_in_target += 1
                if point_x > 0.05:
                    closest_follow_dist = min(closest_follow_dist, point_x)
                continue

            if target_vec_len > 1e-6:
                proj_x = (point_x * target_x + point_y * target_y) / target_vec_len
                proj_y = (point_x * -target_y + point_y * target_x) / target_vec_len
                if (
                    0.0 <= proj_x <= target_vec_len
                    and abs(proj_y) <= RECTANGLE_WIDTH / 2.0
                ):
                    if point_x > 0.05:
                        closest_follow_dist = min(closest_follow_dist, point_x)
                    if proj_y > 0.0 and proj_y > left_y_min:
                        left_y_min = proj_y
                    elif proj_y <= 0.0 and proj_y < right_y_min:
                        right_y_min = proj_y

        repulse_mag = math.hypot(repulse_x, repulse_y)
        if repulse_mag > 1.0:
            repulse_x /= repulse_mag
            repulse_y /= repulse_mag

        self.state.cached_points = points

        if points_in_target > 0:
            new_x = centroid_x / points_in_target
            new_y = centroid_y / points_in_target
            if closest_follow_dist >= STOP_FORWARD_DIST:
                self.state.target_x = new_x
                self.state.target_y = new_y
                target_x = new_x
                target_y = new_y

        if closest_follow_dist > 900.0:
            closest_follow_dist = max(0.05, target_x)

        self._calculate_follow_velocity(
            cmd,
            target_x,
            target_y,
            left_y_min,
            right_y_min,
            repulse_x,
            repulse_y,
            min_obstacle_dist,
            closest_follow_dist,
        )
        return cmd

    def _calculate_follow_velocity(
        self,
        cmd: Twist,
        target_x: float,
        target_y: float,
        left_y_min: float,
        right_y_min: float,
        repulse_x: float,
        repulse_y: float,
        min_obstacle_dist: float,
        closest_follow_dist: float,
    ) -> None:
        proximity = min(target_x, closest_follow_dist, min_obstacle_dist)
        if proximity <= APF_EMERGENCY_DIST:
            return

        control_dist = min(target_x, closest_follow_dist)
        dist_error = control_dist - FOLLOW_DIST

        if control_dist <= STOP_FORWARD_DIST:
            cmd.linear.x = 0.0
        elif abs(dist_error) < DIST_DEADBAND:
            cmd.linear.x = 0.0
        elif dist_error < 0.0:
            cmd.linear.x = dist_error * LINEAR_SCALE_FACTOR * 0.6
        else:
            cmd.linear.x = dist_error * LINEAR_SCALE_FACTOR
            if control_dist < APPROACH_SLOW_START:
                ramp = (control_dist - STOP_FORWARD_DIST) / (
                    APPROACH_SLOW_START - STOP_FORWARD_DIST
                )
                ramp = max(0.0, min(1.0, ramp))
                cmd.linear.x *= ramp

        angle_error = math.atan2(target_y, max(target_x, 0.15))
        if abs(angle_error) < 0.1:
            cmd.angular.z = 0.0
        else:
            cmd.angular.z = angle_error * ANGULAR_SCALE_FACTOR

        lateral_error = -(left_y_min + right_y_min)
        if abs(lateral_error) > 1.0:
            lateral_error = 0.0
        if abs(lateral_error) < 0.03:
            cmd.linear.y = 0.0
        else:
            cmd.linear.y = lateral_error * LINEAR_Y_SCALE_FACTOR

        cmd.linear.x += repulse_x
        cmd.linear.y += repulse_y

        if min_obstacle_dist < APF_SLOWDOWN_DIST:
            slowdown = (min_obstacle_dist - APF_EMERGENCY_DIST) / (
                APF_SLOWDOWN_DIST - APF_EMERGENCY_DIST
            )
            slowdown = max(0.1, min(1.0, slowdown))
            cmd.linear.x *= slowdown

        cmd.linear.x = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, cmd.linear.x))
        cmd.linear.y = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, cmd.linear.y))
        cmd.angular.z = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, cmd.angular.z))