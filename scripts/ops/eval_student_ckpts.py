#!/usr/bin/env python3
"""Deterministic multi-checkpoint evaluator for PROOF Vision Student models.

Evaluates one or more distilled student model_*.pt checkpoints inside a single
ovphysx environment across three fixed protocols:
  1. Clean 30-deg D435i Vision Parkour (all 11 terrains, 500 steps = 10 s):
     measures parkour survival (gap, climb, hurdle, stairs_inv_high_straight),
     overall survival, travel distance, velocity error, torque, action jitter,
     and PROOF gate open rate on valid depth.
  2. Sudden Mid-Walk OOD Visual Corruption with PROOF Gate Active (350 steps):
     clean depth for t < 50 (1.0 s), then sudden full blackout (0.0), full
     saturation (1.0), or heavy Gaussian noise (std=0.35) for t >= 50.
     Measures non-parkour fallback survival, gate closure rate, and closure
     reaction latency (ms).
  3. Ablation on the exact same OOD corruption with ``force_open_gate=True``:
     quantifies the direct survival benefit of PROOF's uncertainty gate.
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import re
import sys

os.environ.setdefault("OMP_NUM_THREADS", "4")
os.environ.setdefault("MKL_NUM_THREADS", "4")

PARKOUR_TERRAINS = ("gap", "climb", "hurdle", "stairs_inv_high_straight")
NON_PARKOUR_TERRAINS = (
    "stairs_30",
    "stairs_30_inv",
    "slope",
    "slope_inv",
    "discrete",
    "stairs_30_straight",
    "stairs_30_inv_straight",
)
OOD_MODES = ("blackout_0", "saturate_1", "heavy_noise")


def parse_args():
    p = argparse.ArgumentParser(description="Evaluate PROOF Vision Student checkpoints deterministically.")
    p.add_argument("--task", type=str, default="Proof-Vision-Parkour-RSSM-Distill-Go2-Play")
    p.add_argument("--run_dir", type=str, required=True, help="Directory containing model_*.pt checkpoints.")
    p.add_argument(
        "--iters",
        type=int,
        nargs="+",
        default=None,
        help="Optional list of iteration numbers to evaluate (defaults to all model_*.pt >= --min_iter).",
    )
    p.add_argument("--min_iter", type=int, default=4000, help="Minimum checkpoint iteration when --iters is omitted.")
    p.add_argument("--steps", type=int, default=500, help="Clean vision eval steps at 50 Hz (500 = 10 s).")
    p.add_argument("--ood_steps", type=int, default=350, help="OOD corruption eval steps at 50 Hz (350 = 7 s).")
    p.add_argument("--ood_onset", type=int, default=50, help="Step at which sudden OOD corruption begins (50 = 1 s).")
    p.add_argument("--envs_per_terrain", type=int, default=20, help="Parallel envs per terrain type.")
    p.add_argument("--level_min", type=int, default=3, help="Min terrain difficulty row (0..9).")
    p.add_argument("--level_max", type=int, default=7, help="Max terrain difficulty row (0..9).")
    p.add_argument("--output_json", type=str, required=True, help="Output JSON summary path.")
    p.add_argument("--physics", type=str, default="ovphysx")
    p.add_argument("--device", type=str, default="cuda:0")
    p.add_argument("--seed", type=int, default=42)
    return p.parse_args()


def discover_checkpoints(run_dir: pathlib.Path, iters: list[int] | None, min_iter: int) -> list[tuple[int, pathlib.Path]]:
    found: list[tuple[int, pathlib.Path]] = []
    for p in run_dir.glob("model_*.pt"):
        m = re.match(r"model_(\d+)\.pt$", p.name)
        if not m:
            continue
        it = int(m.group(1))
        if iters is not None:
            if it in iters:
                found.append((it, p))
        elif it >= min_iter:
            found.append((it, p))
    found.sort(key=lambda x: x[0])
    if not found:
        raise FileNotFoundError(f"No matching model_*.pt checkpoints found in {run_dir}")
    return found


def call_student(student_module, obs, *, force_open_gate: bool = False):
    """Run student policy and return (actions, gate_np, raw_gate_np, std_np)."""
    import torch

    if hasattr(student_module, "forward_with_context"):
        actions, ctx = student_module.forward_with_context(obs, force_open_gate=force_open_gate)
        gate = ctx["gate"].reshape(-1).detach().cpu().numpy()
        raw_gate = ctx["raw_gate"].reshape(-1).detach().cpu().numpy()
        std = torch.exp(0.5 * ctx["log_var"]).mean(dim=-1).detach().cpu().numpy()
        return actions, gate, raw_gate, std
    actions = student_module(obs)
    n = actions.shape[0]
    ones = torch.ones(n, dtype=torch.float32).numpy()
    zeros = torch.zeros(n, dtype=torch.float32).numpy()
    return actions, ones, ones, zeros


def run_student_pass(
    env,
    student_module,
    *,
    env_types_np,
    env_levels_np,
    terrain_names: list[str],
    steps: int,
    ood_onset: int | None,
    force_open_gate: bool,
    seed: int,
) -> dict:
    import numpy as np
    import torch

    device = env.unwrapped.device
    num_envs = env.unwrapped.num_envs
    terrain = env.unwrapped.scene.terrain
    robot = env.unwrapped.scene["robot"]
    cmd_mgr = env.unwrapped.command_manager
    term_mgr = env.unwrapped.termination_manager

    torch.manual_seed(seed)
    np.random.seed(seed)

    # Pin exact terrain columns & difficulty rows before reset
    terrain.terrain_types[:] = torch.as_tensor(env_types_np, device=device, dtype=terrain.terrain_types.dtype)
    terrain.terrain_levels[:] = torch.as_tensor(env_levels_np, device=device, dtype=terrain.terrain_levels.dtype)
    terrain.env_origins[:] = terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]
    env.unwrapped.reset()
    terrain.terrain_types[:] = torch.as_tensor(env_types_np, device=device, dtype=terrain.terrain_types.dtype)
    terrain.terrain_levels[:] = torch.as_tensor(env_levels_np, device=device, dtype=terrain.terrain_levels.dtype)
    terrain.env_origins[:] = terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]
    env.unwrapped.reset()
    student_module.reset()
    obs = env.get_observations()

    init_xy = robot.data.root_pos_w.torch[:, :2].detach().cpu().numpy().copy()
    last_valid_xy = init_xy.copy()
    ever_failed = np.zeros(num_envs, dtype=bool)
    alive_steps = np.zeros(num_envs, dtype=np.int32)
    vel_err_sum = np.zeros(num_envs, dtype=np.float64)
    torque_mean_sum = 0.0
    torque_p99_max = 0.0
    action_rate_sum = 0.0
    prev_actions = None

    # Deterministic OOD corruption mode per env (split evenly across 3 modes per terrain)
    ood_mode_idx = np.arange(num_envs) % len(OOD_MODES)
    idx_black = torch.as_tensor(np.nonzero(ood_mode_idx == 0)[0], device=device, dtype=torch.long)
    idx_sat = torch.as_tensor(np.nonzero(ood_mode_idx == 1)[0], device=device, dtype=torch.long)
    idx_noise = torch.as_tensor(np.nonzero(ood_mode_idx == 2)[0], device=device, dtype=torch.long)

    # Gate & uncertainty telemetry
    gate_hist = np.zeros((steps, num_envs), dtype=np.float32)
    raw_gate_hist = np.zeros((steps, num_envs), dtype=np.float32)
    std_hist = np.zeros((steps, num_envs), dtype=np.float32)
    alive_mask_hist = np.zeros((steps, num_envs), dtype=bool)

    with torch.no_grad():
        for t in range(steps):
            if ood_onset is not None and t >= ood_onset and "depth_image" in obs:
                depth = obs["depth_image"].clone()
                if len(idx_black) > 0:
                    depth[idx_black] = 0.0
                if len(idx_sat) > 0:
                    depth[idx_sat] = 1.0
                if len(idx_noise) > 0:
                    depth[idx_noise] = torch.clamp(depth[idx_noise] + torch.randn_like(depth[idx_noise]) * 0.35, 0.0, 1.0)
                obs = obs.clone()
                obs["depth_image"] = depth

            actions, gate_np, raw_gate_np, std_np = call_student(
                student_module, obs, force_open_gate=force_open_gate
            )
            gate_hist[t] = gate_np
            raw_gate_hist[t] = raw_gate_np
            std_hist[t] = std_np
            alive_mask_hist[t] = ~ever_failed

            if prev_actions is not None:
                action_rate_sum += float(torch.linalg.norm(actions - prev_actions, dim=-1).mean().item())
            prev_actions = actions.clone()

            obs, _, dones, _ = env.step(actions)

            cur_xy = robot.data.root_pos_w.torch[:, :2].detach().cpu().numpy()
            cur_vxy = robot.data.root_lin_vel_b.torch[:, :2].detach().cpu().numpy()
            cmd_vxy = cmd_mgr.get_command("base_velocity")[:, :2].detach().cpu().numpy()
            torq = robot.data.applied_torque.torch.abs()
            torque_mean_sum += float(torq.mean().item())
            torque_p99_max = max(torque_p99_max, float(torch.quantile(torq.reshape(-1), 0.99).item()))

            bad = np.zeros(num_envs, dtype=bool)
            for bname in ("illegal_contact", "bad_orientation"):
                if bname in term_mgr.active_terms:
                    bad |= term_mgr.get_term(bname).detach().cpu().numpy().astype(bool)

            still_ok = ~ever_failed
            last_valid_xy[still_ok & ~bad] = cur_xy[still_ok & ~bad]
            alive_steps[still_ok & ~bad] += 1
            vel_err_sum[still_ok] += np.linalg.norm(cur_vxy[still_ok] - cmd_vxy[still_ok], axis=1)
            ever_failed |= bad
            student_module.reset(dones)

    dist = np.linalg.norm(last_valid_xy - init_xy, axis=1)
    mean_vel_err = vel_err_sum / np.maximum(alive_steps, 1)

    per_terrain = {}
    for col_idx, tname in enumerate(terrain_names):
        mask = env_types_np == col_idx
        if not np.any(mask):
            continue
        m_alive = alive_mask_hist[:, mask]
        g_vals = gate_hist[:, mask][m_alive] if np.any(m_alive) else gate_hist[:, mask].reshape(-1)
        per_terrain[tname] = {
            "surv_rate": float((~ever_failed[mask]).mean()),
            "mean_steps": float(alive_steps[mask].mean()),
            "mean_dist_m": float(dist[mask].mean()),
            "vel_err_mps": float(mean_vel_err[mask].mean()),
            "gate_open_rate": float((g_vals >= 0.5).mean()),
        }

    pk_mask = np.isin([terrain_names[c] for c in env_types_np], list(PARKOUR_TERRAINS))
    npk_mask = ~pk_mask

    # Gate statistics
    # Skip first 15 startup steps (0.3s) while hysteresis gate initializes from 0
    steady_start = min(15, steps - 1)
    steady_alive = alive_mask_hist[steady_start:]
    g_steady = gate_hist[steady_start:][steady_alive] if np.any(steady_alive) else gate_hist[steady_start:].reshape(-1)
    rg_steady = raw_gate_hist[steady_start:][steady_alive] if np.any(steady_alive) else raw_gate_hist[steady_start:].reshape(-1)
    std_steady = std_hist[steady_start:][steady_alive] if np.any(steady_alive) else std_hist[steady_start:].reshape(-1)

    res = {
        "overall_surv": float((~ever_failed).mean()),
        "parkour_surv": float((~ever_failed[pk_mask]).mean()) if np.any(pk_mask) else 0.0,
        "non_parkour_surv": float((~ever_failed[npk_mask]).mean()) if np.any(npk_mask) else 0.0,
        "parkour_dist_m": float(dist[pk_mask].mean()) if np.any(pk_mask) else 0.0,
        "overall_dist_m": float(dist.mean()),
        "vel_err_mps": float(mean_vel_err.mean()),
        "mean_torque_nm": torque_mean_sum / max(steps, 1),
        "p99_torque_nm": torque_p99_max,
        "action_rate_rms": action_rate_sum / max(steps - 1, 1),
        "gate_open_rate": float((g_steady >= 0.5).mean()),
        "raw_gate_mean": float(rg_steady.mean()),
        "uncertainty_std": float(std_steady.mean()),
        "per_terrain": per_terrain,
    }

    if ood_onset is not None and ood_onset < steps:
        pre_s, pre_e = min(20, ood_onset), ood_onset
        post_s = min(ood_onset + 15, steps - 1)  # 0.3s settle after OOD onset
        npk_pre_alive = alive_mask_hist[pre_s:pre_e, npk_mask]
        npk_post_alive = alive_mask_hist[post_s:, npk_mask]

        pre_g = gate_hist[pre_s:pre_e, npk_mask][npk_pre_alive] if np.any(npk_pre_alive) else gate_hist[pre_s:pre_e, npk_mask].reshape(-1)
        post_g = gate_hist[post_s:, npk_mask][npk_post_alive] if np.any(npk_post_alive) else gate_hist[post_s:, npk_mask].reshape(-1)
        post_rg = raw_gate_hist[post_s:, npk_mask][npk_post_alive] if np.any(npk_post_alive) else raw_gate_hist[post_s:, npk_mask].reshape(-1)
        post_std = std_hist[post_s:, npk_mask][npk_post_alive] if np.any(npk_post_alive) else std_hist[post_s:, npk_mask].reshape(-1)

        # Measure reaction latency (ms) for envs that were open at onset-1 and closed after onset
        latencies_ms = []
        for idx in np.nonzero(npk_mask)[0]:
            if ood_onset > 0 and gate_hist[ood_onset - 1, idx] >= 0.5:
                closed_steps = np.nonzero(gate_hist[ood_onset:, idx] < 0.5)[0]
                if len(closed_steps) > 0:
                    latencies_ms.append(float(closed_steps[0] * 20.0))

        per_ood_mode = {}
        for m_i, m_name in enumerate(OOD_MODES):
            mm = npk_mask & (ood_mode_idx == m_i)
            if not np.any(mm):
                continue
            m_post_alive = alive_mask_hist[post_s:, mm]
            mg = gate_hist[post_s:, mm][m_post_alive] if np.any(m_post_alive) else gate_hist[post_s:, mm].reshape(-1)
            per_ood_mode[m_name] = {
                "npk_surv": float((~ever_failed[mm]).mean()),
                "post_gate_closed": float((mg < 0.5).mean()),
                "post_raw_gate": float(raw_gate_hist[post_s:, mm].mean()),
            }

        res["ood_metrics"] = {
            "onset_step": int(ood_onset),
            "pre_ood_gate_open": float((pre_g >= 0.5).mean()) if pre_g.size else 0.0,
            "post_ood_gate_closed": float((post_g < 0.5).mean()) if post_g.size else 0.0,
            "post_ood_raw_gate_mean": float(post_rg.mean()) if post_rg.size else 0.0,
            "post_ood_uncertainty_std": float(post_std.mean()) if post_std.size else 0.0,
            "gate_close_median_ms": float(np.median(latencies_ms)) if latencies_ms else -1.0,
            "gate_close_p90_ms": float(np.percentile(latencies_ms, 90)) if latencies_ms else -1.0,
            "per_mode": per_ood_mode,
        }

    return res


def main():
    args = parse_args()
    sys.argv = [sys.argv[0]]

    import numpy as np
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils.hydra import resolve_task_config
    from locolab.utils.mdp_backend import apply_mdp_backend, make_mdp_env, wrap_z_rl_env
    from locolab.utils.physics import LocomotionPhysicsCfg
    from z_rl.runners import DistillationRunner
    import proof_parkour.tasks  # noqa: F401

    run_dir = pathlib.Path(args.run_dir)
    ckpts = discover_checkpoints(run_dir, args.iters, args.min_iter)
    print(f"[EVAL-STUDENT] Found {len(ckpts)} checkpoints in {run_dir}: {[it for it, _ in ckpts]}")

    lparser = argparse.ArgumentParser()
    add_launcher_args(lparser)
    launch_args, _ = lparser.parse_known_args(["--physics", args.physics, "--device", args.device])

    env_cfg, agent_cfg = resolve_task_config(args.task, "z_rl_cfg_entry_point")
    env_cfg = apply_mdp_backend(env_cfg, "torch")
    _preset = LocomotionPhysicsCfg()
    if hasattr(_preset, args.physics):
        env_cfg.sim.physics = getattr(_preset, args.physics).replace(gpu_max_rigid_patch_count=10 * 2**15)

    # Set up clean 1-column-per-terrain grid across all 11 terrains
    gen = env_cfg.scene.terrain.terrain_generator
    terrain_names = list(gen.sub_terrains.keys())
    n_terr = len(terrain_names)
    for k in terrain_names:
        gen.sub_terrains[k].proportion = 1.0 / n_terr
    gen.num_rows = 10
    gen.num_cols = n_terr
    num_envs = n_terr * args.envs_per_terrain

    env_cfg.seed = args.seed
    env_cfg.sim.device = args.device
    env_cfg.scene.num_envs = num_envs
    env_cfg.scene.terrain.max_init_terrain_level = args.level_max
    env_cfg.scene.height_scanner.debug_vis = False
    if hasattr(env_cfg.scene, "depth_camera") and env_cfg.scene.depth_camera is not None:
        env_cfg.scene.depth_camera.debug_vis = False
        # Disable random training-time corruption so Clean and OOD passes are strictly controlled
        np_cfg = getattr(env_cfg.scene.depth_camera, "noise_pipeline", None)
        if isinstance(np_cfg, dict) and "depth_corruption" in np_cfg:
            np_cfg["depth_corruption"].enabled = False
    if hasattr(env_cfg.events, "enable_depth_dropout_on_non_parkour"):
        env_cfg.events.enable_depth_dropout_on_non_parkour = None
    if hasattr(env_cfg.events, "push_robot_by_setting_velocity"):
        env_cfg.events.push_robot_by_setting_velocity = None
    if hasattr(env_cfg, "curriculum") and hasattr(env_cfg.curriculum, "terrain_levels"):
        env_cfg.curriculum.terrain_levels = None

    env_types_np = np.repeat(np.arange(n_terr, dtype=np.int64), args.envs_per_terrain)
    level_grid = np.round(np.linspace(args.level_min, args.level_max, args.envs_per_terrain)).astype(np.int64)
    env_levels_np = np.tile(level_grid, n_terr)

    results = []
    with launch_simulation(env_cfg, launch_args):
        env = make_mdp_env(args.task, env_cfg, "torch")
        env = wrap_z_rl_env(env, clip_actions=agent_cfg.clip_actions)
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)

        for it, ckpt_path in ckpts:
            print(f"\n--- Evaluating Student model_{it}.pt ---")
            runner.load(str(ckpt_path))
            policy = runner.get_inference_policy(device=env.unwrapped.device)
            student_module = policy if hasattr(policy, "forward_with_context") else runner.alg.student
            student_module.eval()

            clean = run_student_pass(
                env,
                student_module,
                env_types_np=env_types_np,
                env_levels_np=env_levels_np,
                terrain_names=terrain_names,
                steps=args.steps,
                ood_onset=None,
                force_open_gate=False,
                seed=args.seed,
            )
            ood_gated = run_student_pass(
                env,
                student_module,
                env_types_np=env_types_np,
                env_levels_np=env_levels_np,
                terrain_names=terrain_names,
                steps=args.ood_steps,
                ood_onset=args.ood_onset,
                force_open_gate=False,
                seed=args.seed + 1000,
            )
            ood_nogate = run_student_pass(
                env,
                student_module,
                env_types_np=env_types_np,
                env_levels_np=env_levels_np,
                terrain_names=terrain_names,
                steps=args.ood_steps,
                ood_onset=args.ood_onset,
                force_open_gate=True,
                seed=args.seed + 1000,
            )

            om = ood_gated["ood_metrics"]
            score = (
                40.0 * clean["parkour_surv"]
                + 15.0 * clean["overall_surv"]
                + 20.0 * ood_gated["non_parkour_surv"]
                + 10.0 * om["post_ood_gate_closed"]
                + 5.0 * clean["gate_open_rate"]
                + 10.0 * min(clean["parkour_dist_m"] / 8.0, 1.2)
                - 1.5 * clean["vel_err_mps"]
                - 0.25 * clean["action_rate_rms"]
            )
            entry = {
                "iter": it,
                "checkpoint": str(ckpt_path),
                "score": round(float(score), 3),
                "clean_vision": clean,
                "ood_gated": ood_gated,
                "ood_ablation_no_gate": {
                    "non_parkour_surv": ood_nogate["non_parkour_surv"],
                    "overall_surv": ood_nogate["overall_surv"],
                    "vel_err_mps": ood_nogate["vel_err_mps"],
                    "per_mode": ood_nogate["ood_metrics"]["per_mode"],
                },
            }
            results.append(entry)
            pt = clean["per_terrain"]
            print(
                f"model_{it:5d} | score={score:6.2f} | clean_pk={clean['parkour_surv']*100:5.1f}% "
                f"(gap={pt['gap']['surv_rate']*100:4.0f}%, clm={pt['climb']['surv_rate']*100:4.0f}%, "
                f"hrd={pt['hurdle']['surv_rate']*100:4.0f}%, hst={pt['stairs_inv_high_straight']['surv_rate']*100:4.0f}%) "
                f"| clean_all={clean['overall_surv']*100:5.1f}% | clean_gate_open={clean['gate_open_rate']*100:5.1f}% "
                f"| pk_dist={clean['parkour_dist_m']:4.2f}m | torq={clean['mean_torque_nm']:.1f}/{clean['p99_torque_nm']:.1f}Nm "
                f"| act_r={clean['action_rate_rms']:.2f}"
            )
            print(
                f"   [OOD] npk_surv: PROOF_gate={ood_gated['non_parkour_surv']*100:5.1f}% vs "
                f"NO_gate={ood_nogate['non_parkour_surv']*100:5.1f}% "
                f"(delta={(ood_gated['non_parkour_surv']-ood_nogate['non_parkour_surv'])*100:+5.1f}%) "
                f"| gate_closed={om['post_ood_gate_closed']*100:5.1f}% (median {om['gate_close_median_ms']:.0f}ms) "
                f"| std: clean={clean['uncertainty_std']:.3f} -> ood={om['post_ood_uncertainty_std']:.3f}"
            )
            for m_name, md in om["per_mode"].items():
                ng_m = ood_nogate["ood_metrics"]["per_mode"][m_name]
                print(
                    f"      mode={m_name:11s} | surv: gate={md['npk_surv']*100:5.1f}% vs nogate={ng_m['npk_surv']*100:5.1f}% "
                    f"| gate_closed={md['post_gate_closed']*100:5.1f}% | raw_gate={md['post_raw_gate']:.3f}"
                )
        env.close()

    results_sorted = sorted(results, key=lambda r: r["score"], reverse=True)
    best = results_sorted[0]
    summary = {
        "task": args.task,
        "run_dir": str(run_dir),
        "levels": [args.level_min, args.level_max],
        "envs_per_terrain": args.envs_per_terrain,
        "steps": args.steps,
        "ood_steps": args.ood_steps,
        "ood_onset": args.ood_onset,
        "best_iter": best["iter"],
        "best_checkpoint": best["checkpoint"],
        "best_score": best["score"],
        "results": results,
    }
    out_path = pathlib.Path(args.output_json)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\n[BEST_STUDENT] {best['checkpoint']} (iter={best['iter']}, score={best['score']})")
    print(f"[JSON] Saved to {out_path}")


if __name__ == "__main__":
    main()
