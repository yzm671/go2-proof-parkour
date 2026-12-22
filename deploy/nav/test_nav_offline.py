#!/usr/bin/env python3
"""Offline unit & benchmark tests for the pure-NumPy deploy/nav stack (Python 3.8)."""

from __future__ import annotations

import math
import pathlib
import sys
import time
import numpy as np

_REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from deploy.nav.elevation_map import RollingElevationMap
from deploy.nav.global_astar import GlobalAStarPlanner
from deploy.nav.mppi_planner import ParkourMPPIPlanner
from deploy.nav.traversability import (
    TIER_FLAT,
    TIER_HIGH_PARKOUR,
    TIER_LETHAL,
    TIER_MED_PARKOUR,
    ParkourTraversabilityAnalyzer,
)


def _make_synthetic_room_cloud() -> np.ndarray:
    """Create a 3D indoor room point cloud with:
    - Floor z=0.0 across x in [-1, 6], y in [-3, 3]
    - Solid wall (z=0.90 m) at x in [2.0, 2.3], y in [-1.8, 0.4]
    - Medium parkour box (z=0.22 m) at x in [2.0, 3.0], y in [0.5, 2.2]
    - High parkour platform (z=0.36 m) at x in [4.0, 5.2], y in [-1.5, 1.5]
    - Low table overhang (floor z=0.0 + tabletop z=0.62 m) at x in [0.8, 1.4], y in [-2.0, -1.2]
    """
    xs, ys = np.meshgrid(np.arange(-1.0, 6.0, 0.05), np.arange(-2.8, 2.8, 0.05))
    pts = np.stack([xs.ravel(), ys.ravel(), np.zeros_like(xs.ravel())], axis=-1)

    # Medium 22 cm box
    m_box = (pts[:, 0] >= 2.0) & (pts[:, 0] <= 3.0) & (pts[:, 1] >= 0.5) & (pts[:, 1] <= 2.2)
    pts[m_box, 2] = 0.22

    # High 36 cm platform
    h_box = (pts[:, 0] >= 4.0) & (pts[:, 0] <= 5.2) & (pts[:, 1] >= -1.5) & (pts[:, 1] <= 1.5)
    pts[h_box, 2] = 0.36

    # Tall wall 0.90 m
    wall = (pts[:, 0] >= 2.0) & (pts[:, 0] <= 2.3) & (pts[:, 1] >= -1.8) & (pts[:, 1] <= 0.4)
    pts[wall, 2] = 0.90

    # Hollow table overhang (keep floor z=0 AND add tabletop at z=0.62 m -> 0.28 m above base!)
    tx, ty = np.meshgrid(np.arange(0.8, 1.4, 0.05), np.arange(-2.0, -1.2, 0.05))
    table_pts = np.stack([tx.ravel(), ty.ravel(), np.full(tx.size, 0.62)], axis=-1)
    # Add twice so overhang_hits >= 2 triggers cleanly
    return np.concatenate([pts, table_pts], axis=0).astype(np.float32)


def main() -> None:
    pts = _make_synthetic_room_cloud()
    mapper = RollingElevationMap()
    mapper.reset((0.0, 0.0))

    # Ingest 3 scans to stabilize EMA & overhang detection
    t0 = time.perf_counter()
    for _ in range(3):
        local_grid, global_grid = mapper.update(pts, np.array([0.0, 0.0, 0.34]), 0.0)
    map_ms = (time.perf_counter() - t0) * 1000.0 / 3.0

    # 1. Verify overhang detected at tabletop (1.1, -1.6)
    ix, iy = local_grid.world_to_grid(np.array([1.1]), np.array([-1.6]))
    assert bool(local_grid.overhang[ix[0], iy[0]]), "Tabletop overhang should be flagged!"

    # 2. Verify 4-tier classification under aggressive profile (VISION mode)
    trav_agg = ParkourTraversabilityAnalyzer(profile="aggressive")
    tmap_vis = trav_agg.analyze(local_grid, gate_open=True)
    gmap_vis = trav_agg.analyze(global_grid, gate_open=True)

    # Wall at (2.15, -0.5) must be LETHAL
    wx, wy = local_grid.world_to_grid(np.array([2.15]), np.array([-0.5]))
    assert tmap_vis.lethal[wx[0], wy[0]], "0.90 m wall must be LETHAL!"

    # Medium 22 cm box edge at (2.0, 1.3) must be TIER_MED_PARKOUR and NOT lethal!
    bx, by = local_grid.world_to_grid(np.array([2.00]), np.array([1.30]))
    patch_med = tmap_vis.tier[bx[0] - 1 : bx[0] + 2, by[0] - 1 : by[0] + 2]
    assert np.any(patch_med == TIER_MED_PARKOUR), f"Expected TIER_MED_PARKOUR on 22 cm box edge, got {patch_med}"
    assert not tmap_vis.lethal[bx[0], by[0]], "22 cm box edge must NOT be lethal in VISION mode!"

    # High 36 cm platform edge in global map must be TIER_HIGH_PARKOUR under aggressive!
    hx, hy = global_grid.world_to_grid(np.array([4.0]), np.array([0.0]))
    patch_hi = gmap_vis.tier[hx[0] - 1 : hx[0] + 2, hy[0] - 1 : hy[0] + 2]
    assert np.any(patch_hi == TIER_HIGH_PARKOUR), f"Expected TIER_HIGH_PARKOUR on 36 cm platform edge, got {patch_hi}"

    # 3. Verify PROOF Gate-Aware switching: when gate_open=False, 22 cm box becomes LETHAL!
    tmap_blind = trav_agg.analyze(local_grid, gate_open=False)
    gmap_blind = trav_agg.analyze(global_grid, gate_open=False)
    assert tmap_blind.lethal[bx[0], by[0]], "22 cm box MUST become LETHAL when gate_open=False!"

    # 4. Verify Global A* routes THROUGH 22 cm box in VISION mode vs AROUND in BLIND mode!
    astar = GlobalAStarPlanner(cost_multiplier=2.5)
    # Build scenario: 22 cm box blocks y in [-0.8, 0.8] at x in [1.8, 2.8], flat detour around y > 1.2
    xs2, ys2 = np.meshgrid(np.arange(-1.0, 5.5, 0.05), np.arange(-2.5, 2.5, 0.05))
    pts2 = np.stack([xs2.ravel(), ys2.ravel(), np.zeros_like(xs2.ravel())], axis=-1).astype(np.float32)
    box_bar = (pts2[:, 0] >= 1.8) & (pts2[:, 0] <= 2.8) & (pts2[:, 1] >= -1.2) & (pts2[:, 1] <= 1.2)
    pts2[box_bar, 2] = 0.22
    m2 = RollingElevationMap()
    m2.reset((0.0, 0.0))
    for _ in range(3):
        lg2, gg2 = m2.update(pts2, np.array([0.0, 0.0, 0.34]), 0.0)
    gm_vis = trav_agg.analyze(gg2, gate_open=True)
    gm_bld = trav_agg.analyze(gg2, gate_open=False)

    t1 = time.perf_counter()
    path_vis = astar.plan(gm_vis, (0.0, 0.0), (4.0, 0.0))
    path_bld = astar.plan(gm_bld, (0.0, 0.0), (4.0, 0.0))
    astar_ms = (time.perf_counter() - t1) * 1000.0 / 2.0

    max_y_vis = float(np.max(np.abs(path_vis[:, 1])))
    max_y_bld = float(np.max(np.abs(path_bld[:, 1])))
    assert max_y_vis < 0.60, f"VISION A* should take straight shortcut over 22 cm box, got max|y|={max_y_vis:.2f}"
    assert max_y_bld > 1.25, f"BLIND A* MUST reroute around 22 cm box (>1.25 m), got max|y|={max_y_bld:.2f}"

    # 5. Verify MPPI speed, safety & gate-aware velocity capping
    mppi = ParkourMPPIPlanner(profile="aggressive", num_samples=256, horizon_steps=20)
    lm_vis = trav_agg.analyze(lg2, gate_open=True)
    lm_bld = trav_agg.analyze(lg2, gate_open=False)
    out_vis = mppi.solve(robot_xy=np.array([0.0, 0.0]), robot_yaw=0.0, goal_xy=np.array([4.0, 0.0]), tmap=lm_vis, global_path=path_vis)
    out_bld = mppi.solve(robot_xy=np.array([0.0, 0.0]), robot_yaw=0.0, goal_xy=np.array([4.0, 0.0]), tmap=lm_bld, global_path=path_bld)
    assert out_vis.cmd_vel[0] > 0.45, f"Expected forward climb command in VISION, got {out_vis.cmd_vel}"
    assert out_bld.cmd_vel[0] <= trav_agg.profile.max_vx_blind + 1e-3, "BLIND MPPI must respect blind speed cap!"

    print(
        f"DEPLOY/NAV OFFLINE TESTS (5/5): PASS | "
        f"map={map_ms:.2f}ms astar={astar_ms:.2f}ms mppi={out_vis.solve_ms:.2f}ms | "
        f"A* max|y|: VISION={max_y_vis:.2f}m (straight climb) vs BLIND={max_y_bld:.2f}m (safe detour)!"
    )


if __name__ == "__main__":
    main()
