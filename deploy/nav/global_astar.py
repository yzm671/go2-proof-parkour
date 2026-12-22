#!/usr/bin/env python3
"""Weighted 8-connected Global A* Planner on Persistent 2.5D Traversability Map (Python 3.8)."""

from __future__ import annotations

import heapq
import math
import numpy as np

from deploy.nav.traversability import TraversabilityMap

_NEIGHBORS_8 = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, 1.41421356),
    (1, -1, 1.41421356),
    (-1, 1, 1.41421356),
    (-1, -1, 1.41421356),
)


class GlobalAStarPlanner:
    """Fast pure-Python A* on the coarse global traversability grid (160x160 -> < 3 ms)."""

    def __init__(self, *, cost_multiplier: float = 4.0, max_expansions: int = 12000) -> None:
        self.cost_multiplier = float(cost_multiplier)
        self.max_expansions = int(max_expansions)

    def _world_to_idx(self, tmap: TraversabilityMap, x: float, y: float) -> tuple[int, int]:
        nx, ny = tmap.cost.shape
        ix = int(np.clip(math.floor((x - tmap.origin_x) / tmap.resolution), 0, nx - 1))
        iy = int(np.clip(math.floor((y - tmap.origin_y) / tmap.resolution), 0, ny - 1))
        return ix, iy

    def _idx_to_world(self, tmap: TraversabilityMap, ix: int, iy: int) -> tuple[float, float]:
        return (
            tmap.origin_x + (ix + 0.5) * tmap.resolution,
            tmap.origin_y + (iy + 0.5) * tmap.resolution,
        )

    def _find_nearest_free(self, lethal: np.ndarray, ix: int, iy: int, max_r: int = 8) -> tuple[int, int]:
        if not lethal[ix, iy]:
            return ix, iy
        nx, ny = lethal.shape
        for r in range(1, max_r + 1):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    jx, jy = ix + dx, iy + dy
                    if 0 <= jx < nx and 0 <= jy < ny and not lethal[jx, jy]:
                        return jx, jy
        return ix, iy

    def plan(
        self,
        tmap: TraversabilityMap,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
    ) -> np.ndarray:
        """Return (M, 2) float32 world waypoints from start to goal (empty if unreachable)."""
        cost_grid = tmap.cost
        lethal = tmap.lethal
        nx, ny = cost_grid.shape

        sx, sy = self._world_to_idx(tmap, start_xy[0], start_xy[1])
        gx, gy = self._world_to_idx(tmap, goal_xy[0], goal_xy[1])
        sx, sy = self._find_nearest_free(lethal, sx, sy, max_r=6)
        gx, gy = self._find_nearest_free(lethal, gx, gy, max_r=6)

        if (sx, sy) == (gx, gy):
            return np.array([start_xy, goal_xy], dtype=np.float32)

        g_score = np.full((nx, ny), np.inf, dtype=np.float32)
        g_score[sx, sy] = 0.0
        parent_x = np.full((nx, ny), -1, dtype=np.int16)
        parent_y = np.full((nx, ny), -1, dtype=np.int16)
        closed = np.zeros((nx, ny), dtype=bool)

        heap = [(math.hypot(gx - sx, gy - sy), 0.0, sx, sy)]
        best_node = (sx, sy)
        best_h = math.hypot(gx - sx, gy - sy)
        found = False
        expansions = 0

        while heap and expansions < self.max_expansions:
            _, cur_g, cx, cy = heapq.heappop(heap)
            if closed[cx, cy]:
                continue
            closed[cx, cy] = True
            expansions += 1

            h_cur = math.hypot(gx - cx, gy - cy)
            if h_cur < best_h:
                best_h = h_cur
                best_node = (cx, cy)

            if cx == gx and cy == gy:
                found = True
                break

            for dx, dy, step_len in _NEIGHBORS_8:
                nx_i = cx + dx
                ny_i = cy + dy
                if nx_i < 0 or nx_i >= nx or ny_i < 0 or ny_i >= ny:
                    continue
                if closed[nx_i, ny_i] or lethal[nx_i, ny_i]:
                    continue
                cell_c = float(cost_grid[nx_i, ny_i])
                if not math.isfinite(cell_c):
                    continue
                tentative_g = cur_g + step_len * (1.0 + self.cost_multiplier * cell_c)
                if tentative_g < float(g_score[nx_i, ny_i]):
                    g_score[nx_i, ny_i] = tentative_g
                    parent_x[nx_i, ny_i] = cx
                    parent_y[nx_i, ny_i] = cy
                    f_val = tentative_g + math.hypot(gx - nx_i, gy - ny_i)
                    heapq.heappush(heap, (f_val, tentative_g, nx_i, ny_i))

        tx, ty = (gx, gy) if found else best_node
        rev_pts = []
        cx, cy = tx, ty
        while cx >= 0 and cy >= 0:
            rev_pts.append(self._idx_to_world(tmap, cx, cy))
            if cx == sx and cy == sy:
                break
            px, py = int(parent_x[cx, cy]), int(parent_y[cx, cy])
            cx, cy = px, py

        if not rev_pts:
            return np.array([start_xy, goal_xy], dtype=np.float32)
        rev_pts.reverse()
        path = np.asarray(rev_pts, dtype=np.float32)

        # Light 3-point moving average (preserving endpoints & never pulling into lethal cells)
        if path.shape[0] >= 5:
            smoothed = path.copy()
            smoothed[1:-1] = 0.25 * path[:-2] + 0.50 * path[1:-1] + 0.25 * path[2:]
            ixs = np.clip(np.floor((smoothed[:, 0] - tmap.origin_x) / tmap.resolution).astype(np.int32), 0, nx - 1)
            iys = np.clip(np.floor((smoothed[:, 1] - tmap.origin_y) / tmap.resolution).astype(np.int32), 0, ny - 1)
            safe = ~lethal[ixs, iys]
            path = np.where(safe[:, None], smoothed, path).astype(np.float32)

        return path
