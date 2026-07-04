"""Cluster-based target tracking with Kalman filtering and lost-target recovery."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Sequence, Tuple

import numpy as np


class TrackingStatus(str, Enum):
    IDLE = 'idle'
    TRACKING = 'tracking'
    COASTING = 'coasting'
    SEARCHING = 'searching'


@dataclass
class Cluster:
    points: List[Tuple[float, float]]
    centroid: Tuple[float, float]
    radius: float


@dataclass
class TrackerConfig:
    dbscan_eps: float = 0.12
    dbscan_min_pts: int = 4
    cluster_max_radius: float = 0.45
    cluster_min_radius: float = 0.02
    match_gate_base: float = 0.35
    match_gate_velocity_scale: float = 0.4
    match_gate_search_scale: float = 2.5
    coast_max_frames: int = 15
    search_max_frames: int = 40
    process_noise: float = 0.08
    measurement_noise: float = 0.04
    predict_lead: float = 0.12


@dataclass
class TrackerOutput:
    status: TrackingStatus = TrackingStatus.IDLE
    x: float = 0.0
    y: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    matched_cluster: Optional[Cluster] = None
    lost_frames: int = 0
    search_radius: float = 0.0


def _dist2(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return dx * dx + dy * dy


def dbscan_2d(
    points: Sequence[Tuple[float, float]],
    eps: float,
    min_pts: int,
) -> List[List[int]]:
    """Lightweight DBSCAN for 2D scan points."""
    n = len(points)
    if n == 0:
        return []

    eps2 = eps * eps
    labels = [-1] * n
    cluster_id = 0

    neighbors_cache: List[List[int]] = []
    for i in range(n):
        px, py = points[i]
        nbrs: List[int] = []
        for j in range(n):
            qx, qy = points[j]
            dx = px - qx
            dy = py - qy
            if dx * dx + dy * dy <= eps2:
                nbrs.append(j)
        neighbors_cache.append(nbrs)

    for i in range(n):
        if labels[i] != -1:
            continue
        if len(neighbors_cache[i]) < min_pts:
            labels[i] = -1
            continue

        labels[i] = cluster_id
        seeds = list(neighbors_cache[i])
        q = 0
        while q < len(seeds):
            j = seeds[q]
            q += 1
            if labels[j] == -1:
                labels[j] = cluster_id
                if len(neighbors_cache[j]) >= min_pts:
                    for k in neighbors_cache[j]:
                        if k not in seeds:
                            seeds.append(k)
            elif labels[j] >= 0:
                labels[j] = cluster_id
        cluster_id += 1

    grouped: List[List[int]] = [[] for _ in range(cluster_id)]
    for idx, label in enumerate(labels):
        if label >= 0:
            grouped[label].append(idx)
    return [g for g in grouped if g]


def build_clusters(
    points: Sequence[Tuple[float, float]],
    cfg: TrackerConfig,
) -> List[Cluster]:
    clusters: List[Cluster] = []
    if not points:
        return clusters

    groups = dbscan_2d(points, cfg.dbscan_eps, cfg.dbscan_min_pts)
    for group in groups:
        if len(group) < cfg.dbscan_min_pts:
            continue
        pts = [points[i] for i in group]
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        radius = max(math.hypot(p[0] - cx, p[1] - cy) for p in pts)
        if radius < cfg.cluster_min_radius or radius > cfg.cluster_max_radius:
            continue
        clusters.append(Cluster(points=pts, centroid=(cx, cy), radius=radius))
    return clusters


class KalmanCV2D:
    """Constant-velocity Kalman filter for planar target motion."""

    def __init__(self, process_noise: float, measurement_noise: float):
        self.x = np.zeros(4, dtype=np.float64)
        self.P = np.eye(4, dtype=np.float64) * 0.5
        self._q = float(process_noise)
        self._r = float(measurement_noise)
        self.initialized = False

    def reset(self, x: float, y: float) -> None:
        self.x[:] = (x, y, 0.0, 0.0)
        self.P[:] = np.diag([0.05, 0.05, 0.5, 0.5])
        self.initialized = True

    def predict(self, dt: float) -> Tuple[float, float, float, float]:
        if not self.initialized:
            return 0.0, 0.0, 0.0, 0.0

        dt = max(dt, 1e-3)
        F = np.array([
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=np.float64)
        q = self._q
        Q = np.array([
            [dt ** 4 / 4, 0.0, dt ** 3 / 2, 0.0],
            [0.0, dt ** 4 / 4, 0.0, dt ** 3 / 2],
            [dt ** 3 / 2, 0.0, dt ** 2, 0.0],
            [0.0, dt ** 3 / 2, 0.0, dt ** 2],
        ], dtype=np.float64) * q

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        return float(self.x[0]), float(self.x[1]), float(self.x[2]), float(self.x[3])

    def update(self, mx: float, my: float) -> None:
        if not self.initialized:
            self.reset(mx, my)
            return

        H = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ], dtype=np.float64)
        R = np.eye(2, dtype=np.float64) * self._r
        z = np.array([mx, my], dtype=np.float64)
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        I = np.eye(4, dtype=np.float64)
        self.P = (I - K @ H) @ self.P


class TargetTracker:
    """Associate lidar clusters to a user-selected follow target."""

    def __init__(self, cfg: Optional[TrackerConfig] = None):
        self.cfg = cfg or TrackerConfig()
        self._kf = KalmanCV2D(self.cfg.process_noise, self.cfg.measurement_noise)
        self._status = TrackingStatus.IDLE
        self._lost_frames = 0
        self._seed: Optional[Tuple[float, float]] = None
        self._last_cluster: Optional[Cluster] = None

    @property
    def status(self) -> TrackingStatus:
        return self._status

    @property
    def lost_frames(self) -> int:
        return self._lost_frames

    def reset_target(self, x: float, y: float) -> None:
        self._seed = (x, y)
        self._kf.reset(x, y)
        self._status = TrackingStatus.TRACKING
        self._lost_frames = 0
        self._last_cluster = None

    def _match_gate(self) -> float:
        cfg = self.cfg
        speed = math.hypot(float(self._kf.x[2]), float(self._kf.x[3]))
        gate = cfg.match_gate_base + speed * cfg.match_gate_velocity_scale
        if self._status == TrackingStatus.SEARCHING:
            gate *= cfg.match_gate_search_scale
        elif self._status == TrackingStatus.COASTING:
            gate *= 1.0 + 0.08 * self._lost_frames
        return min(gate, 1.8)

    def _pick_cluster(
        self,
        clusters: List[Cluster],
        predicted: Tuple[float, float],
    ) -> Optional[Cluster]:
        if not clusters:
            return None

        gate = self._match_gate()
        gate2 = gate * gate
        anchor = predicted
        if self._seed is not None and self._status == TrackingStatus.SEARCHING:
            anchor = self._seed

        best: Optional[Cluster] = None
        best_score = float('inf')
        for cluster in clusters:
            d2 = _dist2(cluster.centroid, anchor)
            if d2 > gate2:
                continue
            # Prefer clusters near prediction, penalize oversized blobs.
            score = d2 + 0.15 * cluster.radius
            if score < best_score:
                best_score = score
                best = cluster
        return best

    def update(
        self,
        points: Sequence[Tuple[float, float]],
        dt: float,
        seed: Optional[Tuple[float, float]] = None,
    ) -> TrackerOutput:
        if seed is not None:
            self.reset_target(seed[0], seed[1])

        if self._status == TrackingStatus.IDLE:
            if self._seed is None:
                return TrackerOutput(status=TrackingStatus.IDLE)
            self.reset_target(self._seed[0], self._seed[1])

        px, py, vx, vy = self._kf.predict(dt)
        predicted = (
            px + vx * self.cfg.predict_lead,
            py + vy * self.cfg.predict_lead,
        )

        clusters = build_clusters(points, self.cfg)
        matched = self._pick_cluster(clusters, predicted)

        if matched is not None:
            self._kf.update(matched.centroid[0], matched.centroid[1])
            self._status = TrackingStatus.TRACKING
            self._lost_frames = 0
            self._last_cluster = matched
            self._seed = matched.centroid
        else:
            self._lost_frames += 1
            if self._lost_frames <= self.cfg.coast_max_frames:
                self._status = TrackingStatus.COASTING
            elif self._lost_frames <= self.cfg.coast_max_frames + self.cfg.search_max_frames:
                self._status = TrackingStatus.SEARCHING
            else:
                if self._seed is not None:
                    self.reset_target(self._seed[0], self._seed[1])
                self._status = TrackingStatus.SEARCHING
                self._lost_frames = 0

        out_x = float(self._kf.x[0] + self._kf.x[2] * self.cfg.predict_lead)
        out_y = float(self._kf.x[1] + self._kf.x[3] * self.cfg.predict_lead)
        return TrackerOutput(
            status=self._status,
            x=out_x,
            y=out_y,
            vx=float(self._kf.x[2]),
            vy=float(self._kf.x[3]),
            matched_cluster=matched,
            lost_frames=self._lost_frames,
            search_radius=self._match_gate(),
        )