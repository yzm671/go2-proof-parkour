#!/usr/bin/env python3
"""4-Tier Parkour-Aware & PROOF Gate-Aware Traversability Costmap (Python 3.8 / NumPy).

Explicitly encodes PROOF Go2's physical climbing envelope instead of treating
all steps > 5 cm as obstacles:
  - Tier 0: Flat ground / mild slope (<= 6 cm)       -> cost 0.00
  - Tier 1: Low step / stairs (6 .. 16 cm)           -> cost 0.12 (also safe blind!)
  - Tier 2: Medium parkour box/step (16 .. 30 cm)    -> cost 0.28 (VISION + head-on)
  - Tier 3: High parkour platform/hurdle (30..42 cm) -> cost 0.55 (VISION + strict head-on + sprint)
  - Tier 4: Wall (> lethal_step) / overhang / drop   -> LETHAL (inflated by robot radius)
  - Tier 5: Unknown / unobserved                     -> high caution cost

PROOF Gate-Aware Switching:
  When `gate_open == False` (camera occluded / OOD blind fallback), ALL Tier 2
  and Tier 3 high steps (> 14 cm) and sharp drop-offs are dynamically promoted
  to LETHAL and inflated so A* and MPPI automatically reroute onto safe paths!
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from deploy.nav.elevation_map import ElevationGrid

TIER_FLAT = 0
TIER_LOW_STEP = 1
TIER_MED_PARKOUR = 2
TIER_HIGH_PARKOUR = 3
TIER_LETHAL = 4
TIER_UNKNOWN = 5


@dataclass(frozen=True)
class ParkourProfile:
    name: str
    flat_max_step_m: float
    low_step_max_m: float
    med_parkour_max_m: float
    high_parkour_max_m: float
    max_drop_m: float
    blind_max_step_m: float
    blind_max_drop_m: float
    cost_low_step: float
    cost_med_parkour: float
    cost_high_parkour: float
    cost_unknown_vision: float
    cost_unknown_blind: float
    max_vx_vision: float
    max_vx_blind: float


PARKOUR_PROFILES = {
    # First real-robot indoor safety profile (steps up to 22 cm)
    "conservative": ParkourProfile(
        name="conservative",
        flat_max_step_m=0.06,
        low_step_max_m=0.14,
        med_parkour_max_m=0.22,
        high_parkour_max_m=0.22,
        max_drop_m=0.24,
        blind_max_step_m=0.12,
        blind_max_drop_m=0.14,
        cost_low_step=0.12,
        cost_med_parkour=0.28,
        cost_high_parkour=0.60,
        cost_unknown_vision=0.22,
        cost_unknown_blind=0.90,
        max_vx_vision=0.80,
        max_vx_blind=0.50,
    ),
    # Standard indoor parkour profile (medium steps up to 30 cm, high box up to 36 cm)
    "standard": ParkourProfile(
        name="standard",
        flat_max_step_m=0.06,
        low_step_max_m=0.16,
        med_parkour_max_m=0.30,
        high_parkour_max_m=0.36,
        max_drop_m=0.32,
        blind_max_step_m=0.14,
        blind_max_drop_m=0.16,
        cost_low_step=0.12,
        cost_med_parkour=0.28,
        cost_high_parkour=0.55,
        cost_unknown_vision=0.22,
        cost_unknown_blind=0.90,
        max_vx_vision=0.88,
        max_vx_blind=0.52,
    ),
    # Aggressive full-capability parkour profile (high platforms/hurdles up to 42 cm!)
    "aggressive": ParkourProfile(
        name="aggressive",
        flat_max_step_m=0.06,
        low_step_max_m=0.16,
        med_parkour_max_m=0.30,
        high_parkour_max_m=0.42,
        max_drop_m=0.42,
        blind_max_step_m=0.14,
        blind_max_drop_m=0.16,
        cost_low_step=0.12,
        cost_med_parkour=0.26,
        cost_high_parkour=0.50,
        cost_unknown_vision=0.22,
        cost_unknown_blind=0.90,
        max_vx_vision=0.95,
        max_vx_blind=0.52,
    ),
}


@dataclass
class TraversabilityMap:
    origin_x: float
    origin_y: float
    resolution: float
    gate_open: bool
    profile_name: str
    height: np.ndarray        # (nx, ny) float32
    step_height: np.ndarray   # (nx, ny) float32 local height discontinuity (m)
    tier: np.ndarray          # (nx, ny) uint8 TIER_*
    cost: np.ndarray          # (nx, ny) float32 in [0, 1] or np.inf for lethal
    lethal: np.ndarray        # (nx, ny) bool (inflated by robot radius!)
    raw_lethal: np.ndarray    # (nx, ny) bool (before inflation)
    step_nx: np.ndarray       # (nx, ny) float32 uphill step normal X
    step_ny: np.ndarray       # (nx, ny) float32 uphill step normal Y
    step_edge: np.ndarray     # (nx, ny) bool climbable step-edge cells (Tier 1/2/3)


def _binary_dilate_disk(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Pure NumPy disk morphological dilation (zero SciPy/OpenCV requirement)."""
    if radius_cells <= 0 or not np.any(mask):
        return mask.copy()
    nx, ny = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    r = int(radius_cells)
    r2 = r * r + 0.5
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            if dx * dx + dy * dy > r2:
                continue
            sx0 = max(0, -dx)
            sx1 = min(nx, nx - dx)
            sy0 = max(0, -dy)
            sy1 = min(ny, ny - dy)
            dx0 = max(0, dx)
            dx1 = dx0 + (sx1 - sx0)
            dy0 = max(0, dy)
            dy1 = dy0 + (sy1 - sy0)
            out[dx0:dx1, dy0:dy1] |= mask[sx0:sx1, sy0:sy1]
    return out


class ParkourTraversabilityAnalyzer:
    """Convert 2.5D ElevationGrid + live PROOF `gate_open` -> TraversabilityMap."""

    def __init__(
        self,
        *,
        profile: str = "standard",
        robot_inflation_radius_m: float = 0.24,
    ) -> None:
        if profile not in PARKOUR_PROFILES:
            raise ValueError(f"Unknown parkour profile '{profile}'; choose from {list(PARKOUR_PROFILES.keys())}")
        self.profile = PARKOUR_PROFILES[profile]
        self.robot_inflation_radius_m = float(robot_inflation_radius_m)

    def analyze(self, grid: ElevationGrid, *, gate_open: bool = True) -> TraversabilityMap:
        p = self.profile
        h = grid.height
        valid = (grid.hits > 0) & np.isfinite(h)
        nx, ny = h.shape

        # Compute physical +-10 cm neighborhood min/max height across valid cells only
        # (5x5 on 5 cm local grid, 3x3 on 10 cm global grid -> immune to 1-cell LiDAR ring shadows!)
        k = max(1, int(round(0.10 / max(grid.resolution, 1e-3))))
        big = 1e6
        h_for_max = np.where(valid, h, -big)
        h_for_min = np.where(valid, h, +big)
        p_max = np.pad(h_for_max, k, mode="constant", constant_values=-big)
        p_min = np.pad(h_for_min, k, mode="constant", constant_values=+big)

        nbr_max = np.full((nx, ny), -big, dtype=np.float32)
        nbr_min = np.full((nx, ny), +big, dtype=np.float32)
        span = 2 * k + 1
        for dx in range(span):
            for dy in range(span):
                nbr_max = np.maximum(nbr_max, p_max[dx : dx + nx, dy : dy + ny])
                nbr_min = np.minimum(nbr_min, p_min[dx : dx + nx, dy : dy + ny])

        # Local step height: max jump across +-10 cm physical neighborhood
        step_h = np.where(valid & (nbr_max > -1e5) & (nbr_min < 1e5), np.maximum(0.0, nbr_max - nbr_min), 0.0).astype(np.float32)

        # Compute uphill step normal (nx, ny) pointing from low ground -> higher platform
        # using +-k physical span so 1-cell shadows don't zero out normals
        h_safe = np.where(valid, h, 0.0)
        v_f = valid.astype(np.float32)
        p_hs = np.pad(h_safe, k, mode="edge")
        p_vf = np.pad(v_f, k, mode="edge")

        s2 = 2.0 * k * grid.resolution
        s1 = k * grid.resolution
        gx = np.where((p_vf[2 * k :, k:-k] > 0) & (p_vf[:-2 * k, k:-k] > 0), (p_hs[2 * k :, k:-k] - p_hs[:-2 * k, k:-k]) / s2, 0.0)
        gy = np.where((p_vf[k:-k, 2 * k :] > 0) & (p_vf[k:-k, :-2 * k] > 0), (p_hs[k:-k, 2 * k :] - p_hs[k:-k, :-2 * k]) / s2, 0.0)
        gx_f = np.where((p_vf[2 * k :, k:-k] > 0) & valid, (p_hs[2 * k :, k:-k] - h_safe) / s1, 0.0)
        gx_b = np.where((p_vf[:-2 * k, k:-k] > 0) & valid, (h_safe - p_hs[:-2 * k, k:-k]) / s1, 0.0)
        gy_f = np.where((p_vf[k:-k, 2 * k :] > 0) & valid, (p_hs[k:-k, 2 * k :] - h_safe) / s1, 0.0)
        gy_b = np.where((p_vf[k:-k, :-2 * k] > 0) & valid, (h_safe - p_hs[k:-k, :-2 * k]) / s1, 0.0)
        gx = np.where(np.abs(gx) > 1e-3, gx, np.where(np.abs(gx_f) > np.abs(gx_b), gx_f, gx_b))
        gy = np.where(np.abs(gy) > 1e-3, gy, np.where(np.abs(gy_f) > np.abs(gy_b), gy_f, gy_b))

        gnorm = np.hypot(gx, gy)
        step_nx = np.where(gnorm > 0.25, gx / np.maximum(gnorm, 1e-6), 0.0).astype(np.float32)
        step_ny = np.where(gnorm > 0.25, gy / np.maximum(gnorm, 1e-6), 0.0).astype(np.float32)

        tier = np.full((nx, ny), TIER_UNKNOWN, dtype=np.uint8)
        cost = np.full((nx, ny), p.cost_unknown_vision if gate_open else p.cost_unknown_blind, dtype=np.float32)

        if gate_open:
            # VISION mode: unlock full 4-tier parkour envelope!
            t0 = valid & (step_h <= p.flat_max_step_m)
            t1 = valid & (step_h > p.flat_max_step_m) & (step_h <= p.low_step_max_m)
            t2 = valid & (step_h > p.low_step_max_m) & (step_h <= p.med_parkour_max_m)
            t3 = valid & (step_h > p.med_parkour_max_m) & (step_h <= p.high_parkour_max_m)
            t4 = (valid & (step_h > p.high_parkour_max_m)) | grid.overhang

            tier[t0] = TIER_FLAT
            cost[t0] = 0.0
            tier[t1] = TIER_LOW_STEP
            cost[t1] = p.cost_low_step
            tier[t2] = TIER_MED_PARKOUR
            cost[t2] = p.cost_med_parkour
            tier[t3] = TIER_HIGH_PARKOUR
            cost[t3] = p.cost_high_parkour
            tier[t4] = TIER_LETHAL
            cost[t4] = np.inf
        else:
            # BLIND_FALLBACK mode (PROOF gate closed!): dynamically promote high steps (> blind_max_step_m) to LETHAL!
            t0 = valid & (step_h <= p.flat_max_step_m)
            t1 = valid & (step_h > p.flat_max_step_m) & (step_h <= p.blind_max_step_m)
            t4 = (valid & (step_h > p.blind_max_step_m)) | grid.overhang

            tier[t0] = TIER_FLAT
            cost[t0] = 0.0
            tier[t1] = TIER_LOW_STEP
            cost[t1] = 0.35
            tier[t4] = TIER_LETHAL
            cost[t4] = np.inf

        raw_lethal = tier == TIER_LETHAL
        # Inflate ONLY truly lethal obstacles (walls, overhangs, blind-blocked high boxes),
        # NEVER inflate climbable Tier 1/2/3 step edges!
        rad_cells = int(math.ceil(self.robot_inflation_radius_m / grid.resolution))
        lethal = _binary_dilate_disk(raw_lethal, rad_cells)

        # Soft safety buffer 1 cell outside lethal boundary for smooth wall clearance
        soft_wall_ring = _binary_dilate_disk(lethal, max(1, int(round(0.10 / grid.resolution)))) & (~lethal)
        cost = np.where(lethal, np.inf, np.where(soft_wall_ring, np.maximum(cost, 0.70), cost)).astype(np.float32)

        step_edge = (tier == TIER_LOW_STEP) | (tier == TIER_MED_PARKOUR) | (tier == TIER_HIGH_PARKOUR)
        return TraversabilityMap(
            origin_x=grid.origin_x,
            origin_y=grid.origin_y,
            resolution=grid.resolution,
            gate_open=bool(gate_open),
            profile_name=p.name,
            height=h,
            step_height=step_h,
            tier=tier,
            cost=cost,
            lethal=lethal,
            raw_lethal=raw_lethal,
            step_nx=step_nx,
            step_ny=step_ny,
            step_edge=step_edge,
        )
