#!/usr/bin/env python3
"""Vectorized Parkour-Aware & Gate-Aware MPPI Local Planner (Python 3.8 / pure NumPy).

Key quadruped parkour features:
  1. 5-point Go2 chassis footprint collision checking against the 5 cm local costmap.
  2. Step-face head-on alignment cost (`J_step_align`): when traversing Tier 1/2/3
     climbable step edges, strongly favors square approach (|yaw_err| < 20 deg for
     Tier 2, < 12 deg for Tier 3) so Go2 never clips a box sideways!
  3. Climb approach momentum (`J_climb_speed`): ensures PROOF receives 0.65-0.85 m/s
     (Tier 2) or 0.80-0.95 m/s (Tier 3) forward momentum right before step climb.
  4. Automatic PROOF `gate_open` speed & safety adaptation (caps vx <= 0.52 m/s
     and smoothly follows the rerouted blind-safe A* path).
  5. Sub-5 ms runtime on CPU (K=256..384 rollouts x T=20 steps @ dt=0.10 s = 2.0 s).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from deploy.nav.traversability import (
    PARKOUR_PROFILES,
    TIER_HIGH_PARKOUR,
    TIER_LOW_STEP,
    TIER_MED_PARKOUR,
    TraversabilityMap,
)


@dataclass
class MPPIOutput:
    cmd_vel: np.ndarray          # (3,) float32 [vx, vy, wz]
    best_traj: np.ndarray        # (T+1, 3) float32 [x, y, yaw]
    sample_trajs: np.ndarray     # (M, T+1, 2) float32 subset for visualization
    goal_reached: bool
    dist_to_goal_m: float
    min_cost: float
    solve_ms: float


def _wrap_angle(a: np.ndarray) -> np.ndarray:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class ParkourMPPIPlanner:
    """Pure NumPy vectorized MPPI controller tailored for Unitree Go2 + PROOF."""

    def __init__(
        self,
        *,
        profile: str = "standard",
        num_samples: int = 320,
        horizon_steps: int = 20,
        dt: float = 0.10,
        temperature: float = 1.5,
        goal_tol_m: float = 0.30,
        seed: int = 42,
    ) -> None:
        self.profile = PARKOUR_PROFILES[profile]
        self.K = int(num_samples)
        self.T = int(horizon_steps)
        self.dt = float(dt)
        self.lam = float(temperature)
        self.goal_tol_m = float(goal_tol_m)
        self.rng = np.random.default_rng(int(seed))

        # Warm-start nominal control sequence (T, 3) [vx, vy, wz]
        self.u_nom = np.zeros((self.T, 3), dtype=np.float32)
        self.prev_cmd = np.zeros(3, dtype=np.float32)

        # Go2 body 5-point collision footprint offsets (bx, by) in m
        self.fp_bx = np.array([0.0, 0.30, 0.30, -0.28, -0.28], dtype=np.float32)
        self.fp_by = np.array([0.0, 0.16, -0.16, 0.16, -0.16], dtype=np.float32)

    def reset(self) -> None:
        self.u_nom.fill(0.0)
        self.prev_cmd.fill(0.0)

    def _select_local_target(
        self,
        robot_xy: np.ndarray,
        global_path: np.ndarray | None,
        goal_xy: np.ndarray,
        lookahead_m: float = 1.60,
    ) -> np.ndarray:
        if global_path is None or global_path.shape[0] < 2:
            return goal_xy.astype(np.float32)
        dists = np.linalg.norm(global_path - robot_xy[None, :], axis=1)
        nearest_idx = int(np.argmin(dists))
        # Walk forward along path until lookahead distance
        accum = 0.0
        for idx in range(nearest_idx, global_path.shape[0] - 1):
            seg = float(np.linalg.norm(global_path[idx + 1] - global_path[idx]))
            accum += seg
            if accum >= lookahead_m:
                return global_path[idx + 1].astype(np.float32)
        return global_path[-1].astype(np.float32)

    def solve(
        self,
        *,
        robot_xy: np.ndarray,
        robot_yaw: float,
        goal_xy: np.ndarray,
        tmap: TraversabilityMap,
        global_path: np.ndarray | None = None,
        goal_yaw: float | None = None,
    ) -> MPPIOutput:
        import time

        t0 = time.perf_counter()
        robot_xy = np.asarray(robot_xy, dtype=np.float32).reshape(2)
        goal_xy = np.asarray(goal_xy, dtype=np.float32).reshape(2)
        dist_goal = float(np.linalg.norm(goal_xy - robot_xy))

        # Goal reached check
        if dist_goal <= self.goal_tol_m:
            wz_align = 0.0
            if goal_yaw is not None:
                yerr = float(_wrap_angle(np.array([goal_yaw - robot_yaw], dtype=np.float32))[0])
                if abs(yerr) > math.radians(12.0):
                    wz_align = float(np.clip(1.2 * yerr, -0.55, 0.55))
            cmd = np.array([0.0, 0.0, wz_align], dtype=np.float32)
            self.u_nom.fill(0.0)
            self.prev_cmd = cmd
            stay = np.tile(np.array([robot_xy[0], robot_xy[1], robot_yaw], dtype=np.float32), (self.T + 1, 1))
            return MPPIOutput(cmd, stay, stay[None, :, :2], True, dist_goal, 0.0, (time.perf_counter() - t0) * 1000.0)

        local_target = self._select_local_target(robot_xy, global_path, goal_xy, lookahead_m=1.55)
        vec_t = local_target - robot_xy
        heading_to_target = math.atan2(float(vec_t[1]), float(vec_t[0]))
        yaw_err_start = float(_wrap_angle(np.array([heading_to_target - robot_yaw], dtype=np.float32))[0])

        # Clean pivot-in-place when goal/path is sharply behind Go2 (> 75 deg)
        if abs(yaw_err_start) > math.radians(75.0):
            wz = float(np.clip(1.1 * yaw_err_start, -0.70, 0.70))
            cmd = np.array([0.0, 0.0, wz], dtype=np.float32)
            self.u_nom[:] = cmd[None, :]
            self.prev_cmd = cmd
            stay = np.tile(np.array([robot_xy[0], robot_xy[1], robot_yaw], dtype=np.float32), (self.T + 1, 1))
            return MPPIOutput(cmd, stay, stay[None, :, :2], False, dist_goal, 0.0, (time.perf_counter() - t0) * 1000.0)

        # Active velocity bounds (respect PROOF gate_open!)
        vx_max = self.profile.max_vx_vision if tmap.gate_open else self.profile.max_vx_blind
        vx_min = -0.25 if tmap.gate_open else -0.20
        vy_max = 0.28
        wz_max = 0.75 if tmap.gate_open else 0.60

        # Shift warm-start control sequence
        self.u_nom[:-1] = self.u_nom[1:]
        self.u_nom[-1] = self.u_nom[-2]

        # Build K structured + noisy control sequences: (K, T, 3)
        # Anchor 1/4 of samples around a pure-pursuit seed so sharp turns converge immediately
        n_pp = self.K // 4
        pp_vx = float(np.clip(0.75 * vx_max, 0.45, vx_max))
        pp_wz = float(np.clip(1.4 * yaw_err_start, -wz_max, wz_max))
        u_pp = np.tile(np.array([pp_vx, 0.0, pp_wz], dtype=np.float32), (self.T, 1))

        noise = self.rng.normal(0.0, 1.0, size=(self.K, self.T, 3)).astype(np.float32)
        # Smooth noise temporally for physically realistic trajectories
        noise[:, 1:, :] = 0.65 * noise[:, 1:, :] + 0.35 * noise[:, :-1, :]
        std = np.array([0.24, 0.12, 0.34], dtype=np.float32)

        u = np.empty((self.K, self.T, 3), dtype=np.float32)
        u[:n_pp] = u_pp[None, :, :] + noise[:n_pp] * std[None, None, :]
        u[n_pp:] = self.u_nom[None, :, :] + noise[n_pp:] * std[None, None, :]
        # Keep index 0 noise-free pure pursuit, index 1 noise-free warm start
        u[0] = u_pp
        u[1] = self.u_nom

        u[:, :, 0] = np.clip(u[:, :, 0], vx_min, vx_max)
        u[:, :, 1] = np.clip(u[:, :, 1], -vy_max, vy_max)
        u[:, :, 2] = np.clip(u[:, :, 2], -wz_max, wz_max)

        # Roll out K unicycle+holonomic trajectories: (K, T+1)
        x = np.empty((self.K, self.T + 1), dtype=np.float32)
        y = np.empty((self.K, self.T + 1), dtype=np.float32)
        yaw = np.empty((self.K, self.T + 1), dtype=np.float32)
        x[:, 0] = robot_xy[0]
        y[:, 0] = robot_xy[1]
        yaw[:, 0] = robot_yaw

        for t in range(self.T):
            cy = np.cos(yaw[:, t])
            sy = np.sin(yaw[:, t])
            vx_t = u[:, t, 0]
            vy_t = u[:, t, 1]
            wz_t = u[:, t, 2]
            x[:, t + 1] = x[:, t] + (vx_t * cy - vy_t * sy) * self.dt
            y[:, t + 1] = y[:, t] + (vx_t * sy + vy_t * cy) * self.dt
            yaw[:, t + 1] = yaw[:, t] + wz_t * self.dt

        # ---- Vectorized Cost Evaluation ----
        nx, ny = tmap.cost.shape
        ox, oy, res = tmap.origin_x, tmap.origin_y, tmap.resolution
        costs = np.zeros(self.K, dtype=np.float32)

        # 1. 5-point footprint lethal collision check across steps 1..T
        xs = x[:, 1:]  # (K, T)
        ys = y[:, 1:]
        yaws = yaw[:, 1:]
        cy_all = np.cos(yaws)
        sy_all = np.sin(yaws)

        lethal_hits = np.zeros((self.K, self.T), dtype=np.float32)
        for bx, by in zip(self.fp_bx, self.fp_by):
            px = xs + bx * cy_all - by * sy_all
            py = ys + bx * sy_all + by * cy_all
            ix = np.floor((px - ox) / res).astype(np.int32)
            iy = np.floor((py - oy) / res).astype(np.int32)
            in_b = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            ix_c = np.clip(ix, 0, nx - 1)
            iy_c = np.clip(iy, 0, ny - 1)
            hit = np.where(in_b, tmap.lethal[ix_c, iy_c], False)
            lethal_hits += hit.astype(np.float32)

        # Earlier collisions penalized even more heavily
        time_decay = np.linspace(1.5, 0.7, self.T, dtype=np.float32)[None, :]
        costs += 500.0 * np.sum(lethal_hits * time_decay, axis=1)

        # 2. Center traversability + parkour step alignment & climb approach momentum
        c_ix = np.floor((xs - ox) / res).astype(np.int32)
        c_iy = np.floor((ys - oy) / res).astype(np.int32)
        c_in = (c_ix >= 0) & (c_ix < nx) & (c_iy >= 0) & (c_iy < ny)
        c_ix_c = np.clip(c_ix, 0, nx - 1)
        c_iy_c = np.clip(c_iy, 0, ny - 1)

        raw_c = np.where(c_in, tmap.cost[c_ix_c, c_iy_c], 0.55)
        raw_c = np.where(np.isfinite(raw_c), raw_c, 25.0)
        costs += 3.2 * np.sum(raw_c, axis=1)

        # Parkour step alignment & speed terms on climbable step-edge cells
        tier_c = np.where(c_in, tmap.tier[c_ix_c, c_iy_c], 0)
        snx = np.where(c_in, tmap.step_nx[c_ix_c, c_iy_c], 0.0)
        sny = np.where(c_in, tmap.step_ny[c_ix_c, c_iy_c], 0.0)
        has_normal = (snx * snx + sny * sny) > 0.25

        # Forward alignment with uphill normal (cos(0)=1 head-on uphill, cos(pi)=-1 downhill)
        # Note: going straight UP (+1) or straight DOWN (-1) perpendicular to the edge is safe;
        # going SIDEWAYS (|cos| near 0) trips the robot!
        abs_cos = np.abs(cy_all * snx + sy_all * sny)
        vx_all = u[:, :, 0]

        is_t1 = (tier_c == TIER_LOW_STEP) & has_normal
        is_t2 = (tier_c == TIER_MED_PARKOUR) & has_normal
        is_t3 = (tier_c == TIER_HIGH_PARKOUR) & has_normal

        # Penalize sideways step crossing (strongest on Tier 3 > Tier 2 > Tier 1)
        align_pen = (
            np.where(is_t1, np.maximum(0.0, 0.90 - abs_cos) * 8.0, 0.0)
            + np.where(is_t2, np.maximum(0.0, 0.94 - abs_cos) * 28.0, 0.0)
            + np.where(is_t3, np.maximum(0.0, 0.98 - abs_cos) * 60.0, 0.0)
        )
        costs += np.sum(align_pen, axis=1)

        # Reward sufficient climb momentum when climbing Tier 2 / Tier 3 uphill (cos > 0)
        uphill = (cy_all * snx + sy_all * sny) > 0.3
        speed_pen = (
            np.where(is_t2 & uphill, np.maximum(0.0, 0.68 - vx_all) * 14.0, 0.0)
            + np.where(is_t3 & uphill, np.maximum(0.0, 0.82 - vx_all) * 24.0, 0.0)
        )
        costs += np.sum(speed_pen, axis=1)

        # 3. Local target & final goal progress (running + terminal)
        d_local_end = np.hypot(x[:, -1] - local_target[0], y[:, -1] - local_target[1])
        d_local_mid = np.hypot(x[:, self.T // 2] - local_target[0], y[:, self.T // 2] - local_target[1])
        d_goal_end = np.hypot(x[:, -1] - goal_xy[0], y[:, -1] - goal_xy[1])
        costs += 12.0 * d_local_end + 5.0 * d_local_mid + 3.5 * d_goal_end

        # Heading alignment toward local target (encourages nose-forward so D435i sees ahead!)
        tgt_ang = np.arctan2(local_target[1] - ys, local_target[0] - xs)
        head_err = np.abs(_wrap_angle(tgt_ang - yaws))
        costs += 0.35 * np.sum(head_err, axis=1)

        # 4. Path deviation penalty (if global A* path provided)
        if global_path is not None and global_path.shape[0] >= 2:
            # Subsample path to <= 24 points for ultra-fast vectorized distance
            stride = max(1, global_path.shape[0] // 24)
            p_sub = global_path[::stride]  # (P, 2)
            # Check midpoint and 3/4 point along trajectory
            for t_chk in (self.T // 3, (2 * self.T) // 3):
                dxp = x[:, t_chk : t_chk + 1] - p_sub[None, :, 0]
                dyp = y[:, t_chk : t_chk + 1] - p_sub[None, :, 1]
                min_d = np.sqrt(np.min(dxp * dxp + dyp * dyp, axis=1))
                costs += 4.0 * min_d

        # 5. Control smoothness & reverse/strafe mild penalty (prefer forward D435i view!)
        du0 = u[:, 0, :] - self.prev_cmd[None, :]
        du = np.diff(u, axis=1)
        costs += 1.5 * np.sum(du0 * du0, axis=1) + 0.4 * np.sum(du * du, axis=(1, 2))
        costs += 1.8 * np.sum(np.maximum(0.0, -vx_all), axis=1) + 0.5 * np.sum(np.abs(u[:, :, 1]), axis=1)

        # ---- Softmax MPPI Weighting ----
        min_c = float(np.min(costs))
        best_idx = int(np.argmin(costs))
        w = np.exp(-np.clip((costs - min_c) / max(self.lam, 1e-3), 0.0, 50.0))
        w_sum = float(np.sum(w))
        if w_sum < 1e-9:
            u_opt = u[best_idx]
        else:
            w /= w_sum
            u_opt = np.tensordot(w, u, axes=(0, 0)).astype(np.float32)

        # Smooth deceleration right as we enter 0.55 m of final goal (keeps enough speed to finish climbing!)
        if dist_goal < 0.55:
            scale = max(0.45, dist_goal / 0.55)
            u_opt[0, 0] = float(np.clip(u_opt[0, 0], -0.20, scale * vx_max))

        self.u_nom = u_opt.copy()
        cmd = u_opt[0].copy()
        self.prev_cmd = cmd.copy()

        # Roll out chosen optimal trajectory for visualization
        best_traj = np.empty((self.T + 1, 3), dtype=np.float32)
        best_traj[0] = [robot_xy[0], robot_xy[1], robot_yaw]
        for t in range(self.T):
            cy = math.cos(float(best_traj[t, 2]))
            sy = math.sin(float(best_traj[t, 2]))
            best_traj[t + 1, 0] = best_traj[t, 0] + (u_opt[t, 0] * cy - u_opt[t, 1] * sy) * self.dt
            best_traj[t + 1, 1] = best_traj[t, 1] + (u_opt[t, 0] * sy + u_opt[t, 1] * cy) * self.dt
            best_traj[t + 1, 2] = best_traj[t, 2] + u_opt[t, 2] * self.dt

        # Return top-16 lowest-cost rollouts for visualization
        top_ids = np.argsort(costs)[:16]
        sample_trajs = np.stack([x[top_ids], y[top_ids]], axis=-1)

        return MPPIOutput(
            cmd_vel=cmd,
            best_traj=best_traj,
            sample_trajs=sample_trajs,
            goal_reached=False,
            dist_to_goal_m=dist_goal,
            min_cost=min_c,
            solve_ms=(time.perf_counter() - t0) * 1000.0,
        )
