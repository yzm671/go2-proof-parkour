#!/usr/bin/env python3
"""Deterministic multi-checkpoint evaluator for PROOF Heightmap Teacher models.

Evaluates a list of model_*.pt checkpoints inside a single ovphysx environment
across two fixed protocols:
  1. Perceptive parkour (exterio_mask = 1) on all 11 terrains (gap, climb,
     hurdle, stairs_inv_high_straight, straight stairs, rough/slopes/stairs).
  2. Blind proprioceptive fallback (exterio_mask = 0) on the 7 non-parkour
     terrains to ensure the teacher retains strong OOD fallback behavior.

Reports survival rate, parkour distance, velocity tracking error, peak/mean
joint torque, action smoothness, and a composite selection score, and writes
full results to a JSON file.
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


def parse_args():
    p = argparse.ArgumentParser(description="Evaluate multiple PROOF Teacher checkpoints deterministically.")
    p.add_argument("--task", type=str, default="Proof-Heightmap-Parkour-PPO-Go2-Play")
    p.add_argument("--run_dir", type=str, required=True, help="Directory containing model_*.pt checkpoints.")
    p.add_argument(
        "--iters",
        type=int,
        nargs="+",
        default=None,
        help="Optional list of iteration numbers to evaluate (defaults to all model_*.pt >= 5000).",
    )
    p.add_argument("--min_iter", type=int, default=5000, help="Minimum checkpoint iteration when --iters is omitted.")
    p.add_argument("--steps", type=int, default=500, help="Perceptive eval steps at 50 Hz (500 = 10s).")
    p.add_argument("--blind_steps", type=int, default=350, help="Blind fallback eval steps at 50 Hz (350 = 7s).")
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


def run_eval_pass(
    env,
    policy,
    *,
    env_types_np,
    env_levels_np,
    terrain_names: list[str],
    steps: int,
    force_blind: bool,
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
    # Re-pin in case reset randomized levels
    terrain.terrain_types[:] = torch.as_tensor(env_types_np, device=device, dtype=terrain.terrain_types.dtype)
    terrain.terrain_levels[:] = torch.as_tensor(env_levels_np, device=device, dtype=terrain.terrain_levels.dtype)
    terrain.env_origins[:] = terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]
    env.unwrapped.reset()
    policy.reset()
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

    with torch.inference_mode():
        for t in range(steps):
            if force_blind and "exterio_mask" in obs:
                obs["exterio_mask"][:] = 0.0
            elif (not force_blind) and "exterio_mask" in obs:
                obs["exterio_mask"][:] = 1.0

            actions = policy(obs)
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
            policy.reset(dones)

    dist = np.linalg.norm(last_valid_xy - init_xy, axis=1)
    mean_vel_err = vel_err_sum / np.maximum(alive_steps, 1)

    per_terrain = {}
    for col_idx, tname in enumerate(terrain_names):
        mask = env_types_np == col_idx
        if not np.any(mask):
            continue
        per_terrain[tname] = {
            "surv_rate": float((~ever_failed[mask]).mean()),
            "mean_steps": float(alive_steps[mask].mean()),
            "mean_dist_m": float(dist[mask].mean()),
            "vel_err_mps": float(mean_vel_err[mask].mean()),
        }

    pk_mask = np.isin([terrain_names[c] for c in env_types_np], list(PARKOUR_TERRAINS))
    npk_mask = ~pk_mask
    return {
        "overall_surv": float((~ever_failed).mean()),
        "parkour_surv": float((~ever_failed[pk_mask]).mean()) if np.any(pk_mask) else 0.0,
        "non_parkour_surv": float((~ever_failed[npk_mask]).mean()) if np.any(npk_mask) else 0.0,
        "parkour_dist_m": float(dist[pk_mask].mean()) if np.any(pk_mask) else 0.0,
        "overall_dist_m": float(dist.mean()),
        "vel_err_mps": float(mean_vel_err.mean()),
        "mean_torque_nm": torque_mean_sum / max(steps, 1),
        "p99_torque_nm": torque_p99_max,
        "action_rate_rms": action_rate_sum / max(steps - 1, 1),
        "per_terrain": per_terrain,
    }


def main():
    args = parse_args()
    sys.argv = [sys.argv[0]]

    import numpy as np
    import torch
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils.hydra import resolve_task_config
    from locolab.utils.mdp_backend import apply_mdp_backend, make_mdp_env, wrap_z_rl_env
    from locolab.utils.physics import LocomotionPhysicsCfg
    from z_rl.runners import OnPolicyRunner
    import proof_parkour.tasks  # noqa: F401

    run_dir = pathlib.Path(args.run_dir)
    ckpts = discover_checkpoints(run_dir, args.iters, args.min_iter)
    print(f"[EVAL] Found {len(ckpts)} checkpoints in {run_dir}: {[it for it, _ in ckpts]}")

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
    if hasattr(env_cfg.scene, "feet_volume_points") and env_cfg.scene.feet_volume_points is not None:
        env_cfg.scene.feet_volume_points.debug_vis = False
    if hasattr(env_cfg.scene.terrain, "virtual_obstacles") and env_cfg.scene.terrain.virtual_obstacles:
        for vo in env_cfg.scene.terrain.virtual_obstacles.values():
            vo.debug_vis = False
    # Disable random push & curriculum auto-change during evaluation
    if hasattr(env_cfg.events, "push_robot_by_setting_velocity"):
        env_cfg.events.push_robot_by_setting_velocity = None
    if hasattr(env_cfg, "curriculum") and hasattr(env_cfg.curriculum, "terrain_levels"):
        env_cfg.curriculum.terrain_levels = None

    # Deterministic (terrain_col, level) assignment
    env_types_np = np.repeat(np.arange(n_terr, dtype=np.int64), args.envs_per_terrain)
    level_grid = np.round(np.linspace(args.level_min, args.level_max, args.envs_per_terrain)).astype(np.int64)
    env_levels_np = np.tile(level_grid, n_terr)

    results = []
    with launch_simulation(env_cfg, launch_args):
        env = make_mdp_env(args.task, env_cfg, "torch")
        env = wrap_z_rl_env(env, clip_actions=agent_cfg.clip_actions)
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)

        for it, ckpt_path in ckpts:
            print(f"\n--- Evaluating model_{it}.pt ---")
            runner.load(str(ckpt_path))
            policy = runner.get_inference_policy(device=env.unwrapped.device)

            perc = run_eval_pass(
                env,
                policy,
                env_types_np=env_types_np,
                env_levels_np=env_levels_np,
                terrain_names=terrain_names,
                steps=args.steps,
                force_blind=False,
                seed=args.seed,
            )
            blind = run_eval_pass(
                env,
                policy,
                env_types_np=env_types_np,
                env_levels_np=env_levels_np,
                terrain_names=terrain_names,
                steps=args.blind_steps,
                force_blind=True,
                seed=args.seed + 1000,
            )

            # Composite score: prioritize parkour survival (45%), overall survival (20%),
            # blind fallback survival on non-parkour (20%), normalized parkour progress (15%),
            # minus small penalty for high torque / action jitter.
            score = (
                45.0 * perc["parkour_surv"]
                + 20.0 * perc["overall_surv"]
                + 20.0 * blind["non_parkour_surv"]
                + 15.0 * min(perc["parkour_dist_m"] / 8.0, 1.2)
                - 1.5 * perc["vel_err_mps"]
                - 0.25 * perc["action_rate_rms"]
            )
            entry = {
                "iter": it,
                "checkpoint": str(ckpt_path),
                "score": round(float(score), 3),
                "perceptive": perc,
                "blind_fallback": {
                    "non_parkour_surv": blind["non_parkour_surv"],
                    "overall_surv": blind["overall_surv"],
                    "vel_err_mps": blind["vel_err_mps"],
                },
            }
            results.append(entry)
            pt = perc["per_terrain"]
            print(
                f"model_{it:5d} | score={score:6.2f} | pk_surv={perc['parkour_surv']*100:5.1f}% "
                f"(gap={pt['gap']['surv_rate']*100:4.0f}%, clm={pt['climb']['surv_rate']*100:4.0f}%, "
                f"hrd={pt['hurdle']['surv_rate']*100:4.0f}%, hst={pt['stairs_inv_high_straight']['surv_rate']*100:4.0f}%) "
                f"| all_surv={perc['overall_surv']*100:5.1f}% | blind_npk={blind['non_parkour_surv']*100:5.1f}% "
                f"| pk_dist={perc['parkour_dist_m']:4.2f}m | v_err={perc['vel_err_mps']:.2f} "
                f"| torq={perc['mean_torque_nm']:.1f}/{perc['p99_torque_nm']:.1f}Nm | act_r={perc['action_rate_rms']:.2f}"
            )
        env.close()

    results_sorted = sorted(results, key=lambda r: r["score"], reverse=True)
    best = results_sorted[0]
    summary = {
        "run_dir": str(run_dir),
        "levels": [args.level_min, args.level_max],
        "envs_per_terrain": args.envs_per_terrain,
        "steps": args.steps,
        "blind_steps": args.blind_steps,
        "best_iter": best["iter"],
        "best_checkpoint": best["checkpoint"],
        "best_score": best["score"],
        "results": results,
    }
    out_path = pathlib.Path(args.output_json)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    print("\n================ SUMMARY TABLE (sorted by score) ================")
    for r in results_sorted:
        p = r["perceptive"]
        b = r["blind_fallback"]
        print(
            f"model_{r['iter']:5d}.pt | score={r['score']:6.2f} | pk_surv={p['parkour_surv']*100:5.1f}% | "
            f"all_surv={p['overall_surv']*100:5.1f}% | blind_npk={b['non_parkour_surv']*100:5.1f}% | "
            f"pk_dist={p['parkour_dist_m']:4.2f}m | v_err={p['vel_err_mps']:.2f} | "
            f"torq={p['mean_torque_nm']:.1f}/{p['p99_torque_nm']:.1f}Nm | act_r={p['action_rate_rms']:.2f}"
        )
    print(f"\n[BEST_CHECKPOINT] {best['checkpoint']} (iter={best['iter']}, score={best['score']})")


if __name__ == "__main__":
    main()
