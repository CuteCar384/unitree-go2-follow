"""Lidar follow tracker: cluster tracking + PID feedforward + APF obstacle handling."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

from go2_follow.target_tracker import TargetTracker, TrackerConfig, TrackingStatus


FOLLOW_DIST = 0.65
RECTANGLE_WIDTH = 0.45

MAX_LINEAR_SPEED = 0.55
MAX_ANGULAR_SPEED = 1.0

ROBOT_FRAME_FRONT = 0.15
ROBOT_FRAME_BACK = 0.35
ROBOT_FRAME_LEFT = 0.15
ROBOT_FRAME_RIGHT = 0.15

APF_INFLUENCE_DIST = 0.55
APF_REPULSE_GAIN = 0.035
APF_SLOWDOWN_DIST = 0.7
APF_STOP_DIST = 0.22

DIST_DEADBAND = 0.03
ANGLE_DEADBAND = 0.05
LATERAL_DEADBAND = 0.02

KP_DIST = 0.75
KD_DIST = 0.35
KP_ANGLE = 1.15
KD_ANGLE = 0.25
KP_LATERAL = 0.9
KFF_VX = 0.55
KFF_VY = 0.45

MAX_LINEAR_ACCEL = 1.2
MAX_ANGULAR_ACCEL = 2.5


@dataclass
class FollowState:
    active: bool = True
    moving_enabled: bool = False
    target_x: float = FOLLOW_DIST
    target_y: float = 0.0
    cached_points: List[Tuple[float, float]] = field(default_factory=list)
    tracking_status: str = TrackingStatus.IDLE.value
    target_vx: float = 0.0
    target_vy: float = 0.0
    lost_frames: int = 0
    search_radius: float = 0.0


@dataclass
class ControlConfig:
    follow_dist: float = FOLLOW_DIST
    kp_dist: float = KP_DIST
    kd_dist: float = KD_DIST
    kp_angle: float = KP_ANGLE
    kd_angle: float = KD_ANGLE
    kp_lateral: float = KP_LATERAL
    kff_vx: float = KFF_VX
    kff_vy: float = KFF_VY


@dataclass
class ControlState:
    prev_dist_err: float = 0.0
    prev_angle_err: float = 0.0
    prev_lateral_err: float = 0.0
    prev_vx: float = 0.0
    prev_vy: float = 0.0
    prev_wz: float = 0.0
    last_stamp_sec: Optional[float] = None


class LidarTracker:
    """Process LaserScan with cluster tracking and responsive holonomic control."""

    def __init__(
        self,
        state: FollowState,
        tracker_cfg: Optional[TrackerConfig] = None,
        control_cfg: Optional[ControlConfig] = None,
    ):
        self.state = state
        self._cfg = control_cfg or ControlConfig()
        self._tracker = TargetTracker(tracker_cfg)
        self._ctrl = ControlState()
        self._tracker.reset_target(state.target_x, state.target_y)

    def reset_target(self, x: float, y: float) -> None:
        self.state.target_x = x
        self.state.target_y = y
        self._tracker.reset_target(x, y)
        self._ctrl = ControlState(last_stamp_sec=self._ctrl.last_stamp_sec)

    def _scan_stamp_sec(self, scan: LaserScan) -> float:
        return float(scan.header.stamp.sec) + float(scan.header.stamp.nanosec) * 1e-9

    def _estimate_dt(self, stamp_sec: float) -> float:
        dt = 0.1
        if self._ctrl.last_stamp_sec is not None:
            dt = stamp_sec - self._ctrl.last_stamp_sec
        self._ctrl.last_stamp_sec = stamp_sec
        return max(0.02, min(dt, 0.35))

    @staticmethod
    def _in_robot_frame(point_x: float, point_y: float) -> bool:
        return (
            -ROBOT_FRAME_BACK < point_x < ROBOT_FRAME_FRONT
            and -ROBOT_FRAME_RIGHT < point_y < ROBOT_FRAME_LEFT
        )

    def _extract_scan_points(
        self,
        scan: LaserScan,
    ) -> Tuple[List[Tuple[float, float]], float, float, float]:
        points: List[Tuple[float, float]] = []
        repulse_x = 0.0
        repulse_y = 0.0
        min_obstacle_dist = 999.0

        for i, raw_range in enumerate(scan.ranges):
            if math.isinf(raw_range) or math.isnan(raw_range):
                continue

            angle = scan.angle_min + i * scan.angle_increment
            point_x = raw_range * math.cos(angle)
            point_y = raw_range * math.sin(angle)
            dist_to_robot = math.hypot(point_x, point_y)

            if self._in_robot_frame(point_x, point_y):
                continue

            points.append((point_x, point_y))

            if dist_to_robot < min_obstacle_dist:
                min_obstacle_dist = dist_to_robot

            if dist_to_robot < APF_INFLUENCE_DIST and point_x > -0.05:
                force = (
                    APF_REPULSE_GAIN
                    * (1.0 / dist_to_robot - 1.0 / APF_INFLUENCE_DIST)
                    / (dist_to_robot * dist_to_robot)
                )
                repulse_x -= force * point_x / dist_to_robot
                repulse_y -= force * point_y / dist_to_robot

        repulse_mag = math.hypot(repulse_x, repulse_y)
        if repulse_mag > 1.0:
            repulse_x /= repulse_mag
            repulse_y /= repulse_mag

        if min_obstacle_dist > 900.0:
            min_obstacle_dist = 999.0

        return points, repulse_x, repulse_y, min_obstacle_dist

    def _ramp_speed(self, dist: float) -> float:
        follow_dist = self._cfg.follow_dist
        if dist >= 1.4:
            return 1.0
        if dist <= follow_dist:
            return 0.35
        return 0.35 + 0.65 * (dist - follow_dist) / (1.4 - follow_dist)

    def _obstacle_scale(self, min_obstacle_dist: float) -> float:
        if min_obstacle_dist >= APF_SLOWDOWN_DIST:
            return 1.0
        if min_obstacle_dist <= APF_STOP_DIST:
            return 0.05
        return (min_obstacle_dist - APF_STOP_DIST) / (APF_SLOWDOWN_DIST - APF_STOP_DIST)

    def _limit_accel(
        self,
        value: float,
        prev: float,
        max_delta: float,
    ) -> float:
        delta = value - prev
        if delta > max_delta:
            return prev + max_delta
        if delta < -max_delta:
            return prev - max_delta
        return value

    def _calculate_follow_velocity(
        self,
        cmd: Twist,
        target_x: float,
        target_y: float,
        target_vx: float,
        target_vy: float,
        tracking_status: TrackingStatus,
        repulse_x: float,
        repulse_y: float,
        min_obstacle_dist: float,
        dt: float,
    ) -> None:
        cfg = self._cfg
        forward_dist = max(target_x, 0.05)
        dist = math.hypot(target_x, target_y)
        dist_error = forward_dist - cfg.follow_dist

        if abs(dist_error) < DIST_DEADBAND:
            dist_error = 0.0

        d_dist = (dist_error - self._ctrl.prev_dist_err) / dt
        self._ctrl.prev_dist_err = dist_error

        vx = cfg.kp_dist * dist_error + cfg.kd_dist * d_dist + cfg.kff_vx * target_vx
        vx *= self._ramp_speed(dist)

        if tracking_status == TrackingStatus.SEARCHING:
            vx *= 0.45
        elif tracking_status == TrackingStatus.COASTING:
            vx *= 0.7

        angle_error = math.atan2(target_y, max(target_x, 0.1))
        if abs(angle_error) < ANGLE_DEADBAND:
            angle_error = 0.0

        d_angle = (angle_error - self._ctrl.prev_angle_err) / dt
        self._ctrl.prev_angle_err = angle_error
        wz = cfg.kp_angle * angle_error + cfg.kd_angle * d_angle

        lateral_error = target_y
        if abs(lateral_error) < LATERAL_DEADBAND:
            lateral_error = 0.0
        d_lateral = (lateral_error - self._ctrl.prev_lateral_err) / dt
        self._ctrl.prev_lateral_err = lateral_error
        vy = cfg.kp_lateral * lateral_error + cfg.kff_vy * target_vy

        cmd.linear.x = vx + repulse_x
        cmd.linear.y = vy + repulse_y
        cmd.angular.z = wz

        obs_scale = self._obstacle_scale(min_obstacle_dist)
        cmd.linear.x *= obs_scale
        cmd.linear.y *= obs_scale

        lin_delta = MAX_LINEAR_ACCEL * dt
        ang_delta = MAX_ANGULAR_ACCEL * dt
        cmd.linear.x = self._limit_accel(cmd.linear.x, self._ctrl.prev_vx, lin_delta)
        cmd.linear.y = self._limit_accel(cmd.linear.y, self._ctrl.prev_vy, lin_delta)
        cmd.angular.z = self._limit_accel(cmd.angular.z, self._ctrl.prev_wz, ang_delta)

        cmd.linear.x = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, cmd.linear.x))
        cmd.linear.y = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, cmd.linear.y))
        cmd.angular.z = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, cmd.angular.z))

        self._ctrl.prev_vx = cmd.linear.x
        self._ctrl.prev_vy = cmd.linear.y
        self._ctrl.prev_wz = cmd.angular.z

    def process_scan(self, scan: LaserScan) -> Twist:
        cmd = Twist()
        if not self.state.active or not scan.ranges:
            return cmd

        stamp_sec = self._scan_stamp_sec(scan)
        dt = self._estimate_dt(stamp_sec)

        points, repulse_x, repulse_y, min_obstacle_dist = self._extract_scan_points(scan)
        self.state.cached_points = points

        track_out = self._tracker.update(points, dt)
        self.state.tracking_status = track_out.status.value
        self.state.target_vx = track_out.vx
        self.state.target_vy = track_out.vy
        self.state.lost_frames = track_out.lost_frames
        self.state.search_radius = track_out.search_radius

        target_x = track_out.x
        target_y = track_out.y
        self.state.target_x = target_x
        self.state.target_y = target_y

        self._calculate_follow_velocity(
            cmd,
            target_x,
            target_y,
            track_out.vx,
            track_out.vy,
            track_out.status,
            repulse_x,
            repulse_y,
            min_obstacle_dist,
            dt,
        )
        return cmd