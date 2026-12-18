"""Evaluate every full test clip with an independent deterministic queue."""

from pathlib import Path
import argparse, hashlib, json, time

import numpy as np
import torch

from supermimic.eval.benchmark import load_policy_from_checkpoint
from supermimic.envs import SuperMimicEnvCfgArgs, make_env
from mjlab.utils.lab_api.math import quat_error_magnitude


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("model", "library", "checkpoint", "out"):
        parser.add_argument("--" + key, type=Path, required=True)
    parser.add_argument("--batch", type=int, default=512)
    args = parser.parse_args()
    checkpoint, test, out, batch = args.checkpoint, args.library, args.out, args.batch
    if batch < 1:
        parser.error("batch must be positive")
    out.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(2)
    with checkpoint.open("rb") as stream:
        sha = hashlib.file_digest(stream, "sha256").hexdigest()
    saved = torch.load(checkpoint, map_location="cpu", weights_only=False)
    iteration = saved["iteration"]
    robot, goal_dim, obs_dim = "k1", 540, 720
    assert saved["config"]["env"]["robot"] == robot
    assert (
        saved["config"]["env"]["anchor_obs"] is False
        and saved["config"]["policy"]["goal_dim"] == goal_dim
    )
    del saved
    policy, cfg = load_policy_from_checkpoint(checkpoint, "cuda:0")
    pack = torch.load(test, weights_only=False, map_location="cpu")
    names = pack["names"]
    del pack
    n = len(names)
    if not n:
        parser.error("empty test library")
    batch = min(batch, n)
    env = make_env(
        SuperMimicEnvCfgArgs(
            npz_files=[str(test)],
            robot=robot,
            model_xml=args.model.resolve(),
            num_envs=batch,
            compact_library=True,
            anchor_obs=False,
            action_noise_std=0.0,
            obs_noise=False,
            reset_noise=False,
            domain_randomization=False,
            sampling_mode="start",
            record_transitions=False,
            episode_length_s=1.0e5,
            seed=0,
        ),
        device="cuda:0",
    )
    try:
        cmd = env.command_manager.get_term("motion")
        lib = cmd.library
        current = torch.arange(batch, device="cuda:0")
        nxt = current + batch
        cmd.forced_frame[:] = lib.clip_start[current]
        obs, _ = env.reset()
        assert obs["policy"].shape == (batch, obs_dim) and obs["goal"].shape == (
            batch,
            goal_dim,
        )
        print("EVALUATION_STARTED", robot, iteration, n, batch, flush=True)
        cmd.forced_frame[:] = lib.clip_start[nxt.clamp_max(n - 1)]
        active = torch.ones(batch, dtype=torch.bool, device="cuda:0")
        steps = torch.zeros(batch, device="cuda:0")
        count = steps.clone()
        reward = steps.clone()
        keys = [
            "root_xy_m",
            "root_height_m",
            "rr_mpjpe_m",
            "global_mpjpe_m",
            "root_orientation_rad",
            "foot_xyz_m",
            "hand_xyz_m",
        ]
        sums = {k: steps.clone() for k in keys}
        maxima = {k: steps.clone() for k in keys}
        foot = [cmd.cfg.body_names.index(s + "_foot_link") for s in ["left", "right"]]
        hand = [cmd.cfg.body_names.index(s + "_hand_link") for s in ["left", "right"]]
        rows = {}
        start = time.time()
        last_report = 0
        while len(rows) < n:
            frame = torch.minimum(cmd.frame + 1, lib.last_frame_of(cmd.frame)).clone()
            obs, rew, term, tout, _ = env.step(policy(obs["policy"], obs["goal"]))
            valid = active & ~(term | tout)
            steps += active
            count += valid
            reward += rew * active
            ref = lib.ref(frame)
            target = lib.bodies(frame)
            rp = cmd.robot_root_pos_w - env.scene.env_origins
            bp = cmd.robot_body_pos_w - env.scene.env_origins[:, None]
            metrics = {
                "root_xy_m": (rp[:, :2] - ref.root_pos_w[:, :2]).norm(dim=-1),
                "root_height_m": abs(rp[:, 2] - ref.root_pos_w[:, 2]),
                "rr_mpjpe_m": (
                    (bp - rp[:, None]) - (target.pos_w - ref.root_pos_w[:, None])
                )
                .norm(dim=-1)
                .mean(-1),
                "global_mpjpe_m": (bp - target.pos_w).norm(dim=-1).mean(-1),
                "root_orientation_rad": quat_error_magnitude(
                    cmd.robot_root_quat_w, ref.root_quat_w
                ),
                "foot_xyz_m": (bp[:, foot] - target.pos_w[:, foot])
                .norm(dim=-1)
                .mean(-1),
                "hand_xyz_m": (bp[:, hand] - target.pos_w[:, hand])
                .norm(dim=-1)
                .mean(-1),
            }
            for k, v in metrics.items():
                sums[k] += torch.where(valid, v, 0.0)
                maxima[k] = torch.maximum(maxima[k], torch.where(valid, v, 0.0))
            ids = ((term | tout) & active).nonzero().flatten()
            for e in ids.tolist():
                i = int(current[e])
                ln = int(lib.clip_len[i])
                st = int(steps[e])
                cnt = int(count[e])
                rows[i] = {
                    "index": i,
                    "name": names[i],
                    "frames": ln,
                    "steps": st,
                    "valid_metric_steps": cnt,
                    "failed": bool(term[e]),
                    "coverage": min(st / max(ln - 1, 1), 1.0),
                    "norm_return": float(reward[e] / max(st, 1) / 0.1),
                    "mean": {
                        k: float(v[e] / cnt) if cnt else None for k, v in sums.items()
                    },
                    "max": {k: float(v[e]) if cnt else None for k, v in maxima.items()},
                }
            if len(ids):
                current[ids] = nxt[ids]
                nxt[ids] += batch
                active[ids] = current[ids] < n
                cmd.forced_frame[ids] = lib.clip_start[nxt[ids].clamp_max(n - 1)]
                for value in [steps, count, reward, *sums.values(), *maxima.values()]:
                    value[ids] = 0
            if len(rows) - last_report >= 100 or len(rows) == n:
                last_report = len(rows)
                status = {
                    "completed": len(rows),
                    "total": n,
                    "elapsed_seconds": time.time() - start,
                }
                (out / "status.json").write_text(json.dumps(status))
                print("EVALUATION_PROGRESS", status, flush=True)
        ordered = [rows[i] for i in range(n)]
        measurable = [x for x in ordered if x["valid_metric_steps"]]
        summary = {
            "checkpoint_iteration": iteration,
            "checkpoint_sha256": sha,
            "anchor_obs": False,
            "goal_dim": goal_dim,
            "num_envs": batch,
            "test_clips": n,
            "completed_without_failure": sum(not x["failed"] for x in ordered),
            "failed": sum(x["failed"] for x in ordered),
            "mean_coverage": float(np.mean([x["coverage"] for x in ordered])),
            "mean_norm_return": float(np.mean([x["norm_return"] for x in ordered])),
            "mean_before_reset": {
                k: float(np.mean([x["mean"][k] for x in measurable])) for k in keys
            },
            "zero_metric_step_clips": n - len(measurable),
            "elapsed_seconds": time.time() - start,
            "protocol": "Full clips from frame zero, no noise or randomization. Root height/tilt termination. Exclude auto-reset states from position errors. Equal clip weighting. No anchor pose.",
        }
        (out / "results.json").write_text(
            json.dumps({"summary": summary, "clips": ordered}, indent=2)
        )
        print("EVALUATION_COMPLETE", json.dumps(summary), flush=True)
    finally:
        env.close()


if __name__ == "__main__":
    main()
