#!/usr/bin/env python3
"""Robot-centric 2.5D rolling elevation map + global coarse map (Python 3.8 / NumPy).

Designed specifically for indoor Unitree Go2 EDU navigation using sparse 11 Hz
Unitree L1 3D LiDAR point clouds:
  - Local rolling map : 6.0 m x 6.0 m @ 0.05 m (120 x 120) for sharp step edges.
  - Global coarse map : 16.0 m x 16.0 m @ 0.10 m (160 x 160) for persistent A*.
  - Self-body masking : removes hits on Go2's own legs/chassis.
  - Ceiling & overhang: strips ceilings (> z_base + 0.65 m) while explicitly
    flagging low overhangs / tables (z_rel in [0.12, 0.55] m above local floor)
    to protect the head-mounted D435i camera.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass
class ElevationGrid:
    """Snapshot of a 2.5D elevation grid in world/odom frame."""

    origin_x: float         # World X of cell (0, 0) minimum corner (m)
    origin_y: float         # World Y of cell (0, 0) minimum corner (m)
    resolution: float       # Cell size (m)
    height: np.ndarray      # (nx, ny) float32 filtered surface height (m), NaN if unobserved
    hits: np.ndarray        # (nx, ny) int32 observation count
    overhang: np.ndarray    # (nx, ny) bool low-overhang / table obstacle mask

    @property
    def shape(self) -> tuple[int, int]:
        return int(self.height.shape[0]), int(self.height.shape[1])

    def world_to_grid(self, x: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        ix = np.floor((x - self.origin_x) / self.resolution).astype(np.int32)
        iy = np.floor((y - self.origin_y) / self.resolution).astype(np.int32)
        return ix, iy

    def grid_to_world(self, ix: np.ndarray, iy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        wx = self.origin_x + (ix.astype(np.float32) + 0.5) * self.resolution
        wy = self.origin_y + (iy.astype(np.float32) + 0.5) * self.resolution
        return wx, wy


class _GridLayer:
    """Internal world-aligned 2.5D elevation grid supporting zero-blur rolling shifts."""

    def __init__(
        self,
        *,
        size_m: float,
        resolution: float,
        rolling: bool,
        ema_alpha: float = 0.45,
        init_center: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        self.resolution = float(resolution)
        self.n = int(round(float(size_m) / self.resolution))
        self.size_m = self.n * self.resolution
        self.rolling = bool(rolling)
        self.ema_alpha = float(ema_alpha)

        self.origin_x = math.floor(init_center[0] / self.resolution) * self.resolution - 0.5 * self.size_m
        self.origin_y = math.floor(init_center[1] / self.resolution) * self.resolution - 0.5 * self.size_m

        self.height = np.full((self.n, self.n), np.nan, dtype=np.float32)
        self.min_z = np.full((self.n, self.n), np.nan, dtype=np.float32)
        self.hits = np.zeros((self.n, self.n), dtype=np.int32)
        self.real_hits = np.zeros((self.n, self.n), dtype=np.int32)
        self.overhang_hits = np.zeros((self.n, self.n), dtype=np.int32)

    def reset(self, center: tuple[float, float] = (0.0, 0.0)) -> None:
        self.origin_x = math.floor(center[0] / self.resolution) * self.resolution - 0.5 * self.size_m
        self.origin_y = math.floor(center[1] / self.resolution) * self.resolution - 0.5 * self.size_m
        self.height.fill(np.nan)
        self.min_z.fill(np.nan)
        self.hits.fill(0)
        self.real_hits.fill(0)
        self.overhang_hits.fill(0)

    def recenter_if_needed(self, robot_x: float, robot_y: float) -> None:
        if not self.rolling:
            return
        target_ox = math.floor(robot_x / self.resolution) * self.resolution - 0.5 * self.size_m
        target_oy = math.floor(robot_y / self.resolution) * self.resolution - 0.5 * self.size_m
        dx = int(round((target_ox - self.origin_x) / self.resolution))
        dy = int(round((target_oy - self.origin_y) / self.resolution))
        if dx == 0 and dy == 0:
            return

        new_h = np.full((self.n, self.n), np.nan, dtype=np.float32)
        new_min = np.full((self.n, self.n), np.nan, dtype=np.float32)
        new_hits = np.zeros((self.n, self.n), dtype=np.int32)
        new_real = np.zeros((self.n, self.n), dtype=np.int32)
        new_ov = np.zeros((self.n, self.n), dtype=np.int32)

        if abs(dx) < self.n and abs(dy) < self.n:
            src_x0 = max(0, dx)
            src_x1 = min(self.n, self.n + dx)
            dst_x0 = max(0, -dx)
            dst_x1 = dst_x0 + (src_x1 - src_x0)

            src_y0 = max(0, dy)
            src_y1 = min(self.n, self.n + dy)
            dst_y0 = max(0, -dy)
            dst_y1 = dst_y0 + (src_y1 - src_y0)

            new_h[dst_x0:dst_x1, dst_y0:dst_y1] = self.height[src_x0:src_x1, src_y0:src_y1]
            new_min[dst_x0:dst_x1, dst_y0:dst_y1] = self.min_z[src_x0:src_x1, src_y0:src_y1]
            new_hits[dst_x0:dst_x1, dst_y0:dst_y1] = self.hits[src_x0:src_x1, src_y0:src_y1]
            new_real[dst_x0:dst_x1, dst_y0:dst_y1] = self.real_hits[src_x0:src_x1, src_y0:src_y1]
            new_ov[dst_x0:dst_x1, dst_y0:dst_y1] = self.overhang_hits[src_x0:src_x1, src_y0:src_y1]

        self.height = new_h
        self.min_z = new_min
        self.hits = new_hits
        self.real_hits = new_real
        self.overhang_hits = new_ov
        self.origin_x += dx * self.resolution
        self.origin_y += dy * self.resolution

    def ingest_points(
        self,
        pts_world: np.ndarray,
        *,
        z_floor_est: float,
        overhang_lo_rel: float = 0.14,
        overhang_hi_rel: float = 0.58,
    ) -> None:
        """Vectorized ingestion of filtered (N, 3) world points."""
        if pts_world.shape[0] == 0:
            return
        ix = np.floor((pts_world[:, 0] - self.origin_x) / self.resolution).astype(np.int32)
        iy = np.floor((pts_world[:, 1] - self.origin_y) / self.resolution).astype(np.int32)
        in_bounds = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        if not np.any(in_bounds):
            return
        ix = ix[in_bounds]
        iy = iy[in_bounds]
        pz = pts_world[in_bounds, 2].astype(np.float32)

        flat_idx = ix * self.n + iy
        # Compute per-cell max and min z in this scan (preserving crisp vertical steps!)
        scan_max = np.full(self.n * self.n, -1e9, dtype=np.float32)
        scan_min = np.full(self.n * self.n, +1e9, dtype=np.float32)
        np.maximum.at(scan_max, flat_idx, pz)
        np.minimum.at(scan_min, flat_idx, pz)

        touched = scan_max > -1e8
        t_idx = np.flatnonzero(touched)
        tx = t_idx // self.n
        ty = t_idx % self.n
        z_hi = scan_max[t_idx]
        z_lo = scan_min[t_idx]

        # Detect hollow overhang (tabletop / shelf): large vertical gap between min & max hits in same cell
        # where lower hit is floor-like and upper hit hangs at robot head height
        is_hollow_overhang = ((z_hi - z_lo) > 0.22) & ((z_hi - z_floor_est) > (0.34 + overhang_lo_rel)) & ((z_hi - z_floor_est) < (0.34 + overhang_hi_rel))

        prev_h = self.height[tx, ty]
        prev_real = self.real_hits[tx, ty]
        first = (prev_real == 0) | (~np.isfinite(prev_h))

        # Use max z of current scan for solid surfaces so box tops stay crisp and never underestimate height
        obs_z = np.where(is_hollow_overhang, z_lo, z_hi)
        # Avoid NaN comparison RuntimeWarning on first-observation cells
        safe_prev = np.where(first, obs_z, prev_h)
        # Fast upward step tracking, smooth noise rejection on flat surfaces
        blended = np.where(
            first,
            obs_z,
            np.where(obs_z > safe_prev + 0.04, 0.75 * obs_z + 0.25 * safe_prev, self.ema_alpha * obs_z + (1.0 - self.ema_alpha) * safe_prev),
        )
        self.height[tx, ty] = blended.astype(np.float32)
        self.min_z[tx, ty] = np.where(first, z_lo, np.minimum(np.where(first, z_lo, self.min_z[tx, ty]), z_lo)).astype(np.float32)
        new_real_cnt = np.minimum(prev_real + 1, 1000)
        self.real_hits[tx, ty] = new_real_cnt
        self.hits[tx, ty] = new_real_cnt

        if np.any(is_hollow_overhang):
            ox = tx[is_hollow_overhang]
            oy = ty[is_hollow_overhang]
            self.overhang_hits[ox, oy] = np.minimum(self.overhang_hits[ox, oy] + 1, 100)

    def seed_robot_footprint(self, robot_x: float, robot_y: float, floor_z: float, radius_m: float = 0.32) -> None:
        """Keep floor immediately under the robot known (LiDAR has a blind cone right underneath).

        Updates cells with zero real LiDAR hits so standing up from lying down refreshes
        the seeded footprint automatically without overwriting any real LiDAR measurement.
        """
        r_cells = max(1, int(math.ceil(radius_m / self.resolution)))
        cx = int(math.floor((robot_x - self.origin_x) / self.resolution))
        cy = int(math.floor((robot_y - self.origin_y) / self.resolution))
        x0, x1 = max(0, cx - r_cells), min(self.n, cx + r_cells + 1)
        y0, y1 = max(0, cy - r_cells), min(self.n, cy + r_cells + 1)
        if x0 >= x1 or y0 >= y1:
            return
        sub_real = self.real_hits[x0:x1, y0:y1]
        no_real = sub_real == 0
        if np.any(no_real):
            sub_h = self.height[x0:x1, y0:y1]
            sub_hits = self.hits[x0:x1, y0:y1]
            sub_h[no_real] = float(floor_z)
            sub_hits[no_real] = np.maximum(sub_hits[no_real], 1)
            self.height[x0:x1, y0:y1] = sub_h
            self.hits[x0:x1, y0:y1] = sub_hits

    def snapshot(self, *, fill_holes: bool = True) -> ElevationGrid:
        h = self.height.copy()
        hits = self.hits.copy()
        if fill_holes:
            h, hits = _edge_preserving_hole_fill(h, hits)
        return ElevationGrid(
            origin_x=self.origin_x,
            origin_y=self.origin_y,
            resolution=self.resolution,
            height=h,
            hits=hits,
            overhang=(self.overhang_hits >= 2),
        )


def _edge_preserving_hole_fill(height: np.ndarray, hits: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Fill isolated 1-cell unobserved holes only when neighbors agree in height (no step smearing!)."""
    valid = (hits > 0) & np.isfinite(height)
    holes = ~valid
    if not np.any(holes):
        return height, hits

    # Gather 4-connected neighbors
    p_h = np.pad(np.where(valid, height, 0.0), 1, mode="constant", constant_values=0.0)
    p_v = np.pad(valid.astype(np.int32), 1, mode="constant", constant_values=0)

    n0, v0 = p_h[:-2, 1:-1], p_v[:-2, 1:-1]
    n1, v1 = p_h[2:, 1:-1], p_v[2:, 1:-1]
    n2, v2 = p_h[1:-1, :-2], p_v[1:-1, :-2]
    n3, v3 = p_h[1:-1, 2:], p_v[1:-1, 2:]

    v_cnt = v0 + v1 + v2 + v3
    mean_h = (n0 + n1 + n2 + n3) / np.maximum(v_cnt, 1)

    # Compute max deviation among valid neighbors to avoid filling across sharp vertical steps
    big = 1e6
    z_hi = np.maximum.reduce([
        np.where(v0 > 0, n0, -big),
        np.where(v1 > 0, n1, -big),
        np.where(v2 > 0, n2, -big),
        np.where(v3 > 0, n3, -big),
    ])
    z_lo = np.minimum.reduce([
        np.where(v0 > 0, n0, +big),
        np.where(v1 > 0, n1, +big),
        np.where(v2 > 0, n2, +big),
        np.where(v3 > 0, n3, +big),
    ])
    fillable = holes & (v_cnt >= 3) & ((z_hi - z_lo) < 0.10)
    if np.any(fillable):
        height = np.where(fillable, mean_h, height).astype(np.float32)
        hits = np.where(fillable, 1, hits).astype(np.int32)
    return height, hits


class RollingElevationMap:
    """Dual-scale elevation mapper: 5 cm local rolling grid + 10 cm global persistent grid."""

    def __init__(
        self,
        *,
        local_size_m: float = 6.0,
        local_res_m: float = 0.05,
        global_size_m: float = 16.0,
        global_res_m: float = 0.10,
        nominal_base_height_m: float = 0.34,
        ceiling_margin_m: float = 0.65,
        min_z_below_base_m: float = 1.20,
    ) -> None:
        self.nominal_base_height_m = float(nominal_base_height_m)
        self.ceiling_margin_m = float(ceiling_margin_m)
        self.min_z_below_base_m = float(min_z_below_base_m)
        self.local_layer = _GridLayer(size_m=local_size_m, resolution=local_res_m, rolling=True, ema_alpha=0.45)
        self.global_layer = _GridLayer(size_m=global_size_m, resolution=global_res_m, rolling=False, ema_alpha=0.35)

    def reset(self, robot_xy: tuple[float, float] = (0.0, 0.0)) -> None:
        self.local_layer.reset(robot_xy)
        self.global_layer.reset(robot_xy)

    def update(self, pts_world: np.ndarray, robot_pos: np.ndarray, robot_yaw: float) -> tuple[ElevationGrid, ElevationGrid]:
        """Filter raw world points, update local + global grids, and return snapshots."""
        rx, ry, rz = float(robot_pos[0]), float(robot_pos[1]), float(robot_pos[2])
        floor_est = rz - self.nominal_base_height_m

        self.local_layer.recenter_if_needed(rx, ry)

        pts = np.asarray(pts_world, dtype=np.float32)
        if pts.ndim == 2 and pts.shape[0] > 0 and pts.shape[1] >= 3:
            pts = pts[:, :3]
            finite = np.all(np.isfinite(pts), axis=1)
            pts = pts[finite]

            # Height bounds relative to current robot base (removes ceilings & noise spikes)
            z_ok = (pts[:, 2] <= rz + self.ceiling_margin_m) & (pts[:, 2] >= rz - self.min_z_below_base_m)
            pts = pts[z_ok]

            # Self-body chassis/leg bounding box filter in robot yaw-aligned frame
            if pts.shape[0] > 0:
                dx = pts[:, 0] - rx
                dy = pts[:, 1] - ry
                c, s = math.cos(-robot_yaw), math.sin(-robot_yaw)
                bx = c * dx - s * dy
                by = s * dx + c * dy
                bz = pts[:, 2] - rz
                in_robot = (bx > -0.42) & (bx < 0.44) & (by > -0.25) & (by < 0.25) & (bz < 0.22)
                pts = pts[~in_robot]

            self.local_layer.ingest_points(pts, z_floor_est=floor_est)
            self.global_layer.ingest_points(pts, z_floor_est=floor_est)

        self.local_layer.seed_robot_footprint(rx, ry, floor_est, radius_m=0.32)
        self.global_layer.seed_robot_footprint(rx, ry, floor_est, radius_m=0.36)

        return self.local_layer.snapshot(fill_holes=True), self.global_layer.snapshot(fill_holes=True)
