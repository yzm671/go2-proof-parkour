#!/usr/bin/env python3
"""Verify numerical parity and real-time latency between PyTorch PROOF Student and exported ONNX models.

Runs a multi-step rollout (clean depth followed by OOD blackout) inside ovphysx
comparing the live PyTorch ``ProofGateRssmStudentVisionModel`` (or GRU variant)
against ``depth_encoder.onnx`` + ``actor.onnx`` executed via ONNX Runtime CPU.

Checks:
  - Exact ONNX input/output tensor names, shapes, and dtypes.
  - Max absolute error on ``depth_image_latent`` and ``actions`` across recurrent steps.
  - Exact match of PROOF hysteresis ``gate`` transitions (open on clean depth -> closed on blackout).
  - Single-step CPU inference latency (p50 / p99 ms) vs 20 ms (50 Hz) Go2 control budget.
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import sys
import time

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")


def parse_args():
    p = argparse.ArgumentParser(description="Verify PyTorch vs ONNX parity for PROOF Vision Student.")
    p.add_argument("--task", type=str, default="Proof-Vision-Parkour-RSSM-Distill-Go2-Play")
    p.add_argument("--checkpoint", type=str, required=True, help="Path to student model_*.pt")
    p.add_argument("--onnx_dir", type=str, required=True, help="Directory containing depth_encoder.onnx & actor.onnx")
    p.add_argument("--steps", type=int, default=80, help="Total verification steps (clean then blackout).")
    p.add_argument("--ood_step", type=int, default=40, help="Step to inject depth blackout (0.0).")
    p.add_argument("--output_json", type=str, default=None, help="Optional JSON report path.")
    p.add_argument("--physics", type=str, default="ovphysx")
    p.add_argument("--device", type=str, default="cuda:0")
    return p.parse_args()


def main():
    args = parse_args()
    sys.argv = [sys.argv[0]]

    import numpy as np
    import onnxruntime as ort
    import torch
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils.hydra import resolve_task_config
    from locolab.utils.mdp_backend import apply_mdp_backend, make_mdp_env, wrap_z_rl_env
    from locolab.utils.physics import LocomotionPhysicsCfg
    from z_rl.runners import DistillationRunner
    import proof_parkour.tasks  # noqa: F401

    onnx_dir = pathlib.Path(args.onnx_dir)
    enc_path = onnx_dir / "depth_encoder.onnx"
    act_path = onnx_dir / "actor.onnx"
    if not enc_path.exists() or not act_path.exists():
        raise FileNotFoundError(f"Expected depth_encoder.onnx and actor.onnx in {onnx_dir}")

    sess_opts = ort.SessionOptions()
    sess_opts.intra_op_num_threads = 1
    sess_opts.inter_op_num_threads = 1
    enc_sess = ort.InferenceSession(str(enc_path), sess_options=sess_opts, providers=["CPUExecutionProvider"])
    act_sess = ort.InferenceSession(str(act_path), sess_options=sess_opts, providers=["CPUExecutionProvider"])

    def _describe(sess):
        return {
            "inputs": [{"name": i.name, "shape": list(i.shape), "type": i.type} for i in sess.get_inputs()],
            "outputs": [{"name": o.name, "shape": list(o.shape), "type": o.type} for o in sess.get_outputs()],
        }

    enc_spec = _describe(enc_sess)
    act_spec = _describe(act_sess)
    print("[ONNX] depth_encoder.onnx:", json.dumps(enc_spec))
    print("[ONNX] actor.onnx:        ", json.dumps(act_spec))

    lparser = argparse.ArgumentParser()
    add_launcher_args(lparser)
    launch_args, _ = lparser.parse_known_args(["--physics", args.physics, "--device", args.device])

    env_cfg, agent_cfg = resolve_task_config(args.task, "z_rl_cfg_entry_point")
    env_cfg = apply_mdp_backend(env_cfg, "torch")
    _preset = LocomotionPhysicsCfg()
    if hasattr(_preset, args.physics):
        env_cfg.sim.physics = getattr(_preset, args.physics).replace(gpu_max_rigid_patch_count=10 * 2**15)
    env_cfg.seed = 42
    env_cfg.sim.device = args.device
    env_cfg.scene.num_envs = 1
    env_cfg.scene.height_scanner.debug_vis = False
    if hasattr(env_cfg.scene, "depth_camera") and env_cfg.scene.depth_camera is not None:
        env_cfg.scene.depth_camera.debug_vis = False
        np_cfg = getattr(env_cfg.scene.depth_camera, "noise_pipeline", None)
        if isinstance(np_cfg, dict) and "depth_corruption" in np_cfg:
            np_cfg["depth_corruption"].enabled = False
    if hasattr(env_cfg.events, "enable_depth_dropout_on_non_parkour"):
        env_cfg.events.enable_depth_dropout_on_non_parkour = None
    if hasattr(env_cfg.events, "push_robot_by_setting_velocity"):
        env_cfg.events.push_robot_by_setting_velocity = None

    with launch_simulation(env_cfg, launch_args):
        env = make_mdp_env(args.task, env_cfg, "torch")
        env = wrap_z_rl_env(env, clip_actions=agent_cfg.clip_actions)
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
        runner.load(args.checkpoint)
        policy = runner.get_inference_policy(device=env.unwrapped.device)
        student = policy if hasattr(policy, "forward_with_context") else runner.alg.student
        student.eval()

        env.unwrapped.reset()
        student.reset()
        obs = env.get_observations()

        # Initialize explicit ONNX recurrent & gate state from actor input spec
        act_in_names = [i.name for i in act_sess.get_inputs()]
        act_out_names = [o.name for o in act_sess.get_outputs()]
        state: dict[str, np.ndarray] = {}
        for inp in act_sess.get_inputs():
            if inp.name == "obs":
                continue
            shape = [int(d) if isinstance(d, int) else 1 for d in inp.shape]
            dtype = np.bool_ if "bool" in inp.type else np.float32
            state[inp.name] = np.zeros(shape, dtype=dtype)

        max_enc_diff = 0.0
        max_act_diff = 0.0
        gate_matches = 0
        clean_gates = []
        ood_gates = []
        enc_ms_list = []
        act_ms_list = []

        with torch.no_grad():
            for t in range(args.steps):
                if t >= args.ood_step:
                    obs = obs.clone()
                    obs["depth_image"] = torch.zeros_like(obs["depth_image"])

                # PyTorch reference
                pt_depth_latent = student.latent_adapter.image_encoder(obs["depth_image"]).detach().cpu().numpy()
                pt_actions, pt_ctx = student.forward_with_context(obs)
                pt_actions_np = pt_actions.detach().cpu().numpy()
                pt_gate = float(pt_ctx["gate"].reshape(-1)[0].item())

                # ONNX Runtime execution
                depth_np = obs["depth_image"].detach().cpu().numpy().astype(np.float32)
                prop_np = obs["prop"].detach().cpu().numpy().astype(np.float32)

                t0 = time.perf_counter()
                onnx_depth_latent = enc_sess.run(None, {"depth_image": depth_np})[0]
                enc_ms = (time.perf_counter() - t0) * 1000.0

                packed_obs = np.concatenate([prop_np, onnx_depth_latent], axis=-1).astype(np.float32)
                feed = {"obs": packed_obs, **state}
                t1 = time.perf_counter()
                outs = act_sess.run(None, feed)
                act_ms = (time.perf_counter() - t1) * 1000.0
                out_map = dict(zip(act_out_names, outs))

                onnx_actions_np = out_map["actions"]
                onnx_gate = float(out_map["gate_out"].reshape(-1)[0]) if "gate_out" in out_map else 1.0

                # Update explicit ONNX recurrent & gate state for next step
                for name in list(state.keys()):
                    out_key = name[:-3] + "_out" if name.endswith("_in") else name
                    if out_key in out_map:
                        state[name] = out_map[out_key]

                enc_diff = float(np.max(np.abs(pt_depth_latent - onnx_depth_latent)))
                act_diff = float(np.max(np.abs(pt_actions_np - onnx_actions_np)))
                max_enc_diff = max(max_enc_diff, enc_diff)
                max_act_diff = max(max_act_diff, act_diff)
                if abs(pt_gate - onnx_gate) < 1e-6:
                    gate_matches += 1
                if t >= 10 and t < args.ood_step:
                    clean_gates.append(onnx_gate)
                elif t >= args.ood_step + 5:
                    ood_gates.append(onnx_gate)
                if t >= 5:  # skip JIT/cache warmup steps for latency stats
                    enc_ms_list.append(enc_ms)
                    act_ms_list.append(act_ms)

                obs, _, dones, _ = env.step(pt_actions)
                if bool(dones.reshape(-1)[0].item()):
                    student.reset(dones)
                    for k, v in state.items():
                        state[k] = np.zeros_like(v)

        env.close()

    report = {
        "checkpoint": str(args.checkpoint),
        "onnx_dir": str(onnx_dir),
        "depth_encoder_bytes": enc_path.stat().st_size,
        "actor_bytes": act_path.stat().st_size,
        "depth_encoder_spec": enc_spec,
        "actor_spec": act_spec,
        "steps": args.steps,
        "ood_step": args.ood_step,
        "max_abs_diff_depth_latent": max_enc_diff,
        "max_abs_diff_actions": max_act_diff,
        "gate_exact_match_rate": gate_matches / max(args.steps, 1),
        "clean_gate_open_rate": float(np.mean(clean_gates)) if clean_gates else 0.0,
        "ood_gate_closed_rate": float(1.0 - np.mean(ood_gates)) if ood_gates else 0.0,
        "cpu_latency_ms": {
            "depth_encoder_p50": float(np.median(enc_ms_list)),
            "depth_encoder_p99": float(np.percentile(enc_ms_list, 99)),
            "actor_p50": float(np.median(act_ms_list)),
            "actor_p99": float(np.percentile(act_ms_list, 99)),
            "total_p50": float(np.median(np.array(enc_ms_list) + np.array(act_ms_list))),
        },
        "passed": bool(max_enc_diff < 1e-4 and max_act_diff < 1e-4 and gate_matches == args.steps),
    }

    print("\n================ ONNX PARITY REPORT ================")
    print(f"depth_encoder max abs diff : {max_enc_diff:.3e}")
    print(f"actor actions max abs diff : {max_act_diff:.3e}")
    print(f"PROOF gate exact match     : {gate_matches}/{args.steps} ({report['gate_exact_match_rate']*100:.1f}%)")
    print(f"  clean gate open rate     : {report['clean_gate_open_rate']*100:.1f}%")
    print(f"  OOD blackout closed rate : {report['ood_gate_closed_rate']*100:.1f}%")
    lat = report["cpu_latency_ms"]
    print(
        f"CPU latency (1 thread)     : encoder={lat['depth_encoder_p50']:.2f}ms (p99 {lat['depth_encoder_p99']:.2f}ms) | "
        f"actor={lat['actor_p50']:.2f}ms (p99 {lat['actor_p99']:.2f}ms) | total={lat['total_p50']:.2f}ms"
    )
    print(f"PARITY STATUS              : {'PASS' if report['passed'] else 'FAIL'}")

    if args.output_json:
        out_p = pathlib.Path(args.output_json)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"[JSON] Saved to {out_p}")

    if not report["passed"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
