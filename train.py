"""Single-GPU Booster K1 training with the no-anchor observation layout."""
import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--envs", type=int, default=24576)
    parser.add_argument("--batch", type=int, default=8192)
    parser.add_argument("--iterations", type=int, default=320000)
    parser.add_argument("--run-name", default="k1-no-anchor")
    parser.add_argument("--resume", type=Path)
    args = parser.parse_args()
    if min(args.envs, args.batch, args.iterations) < 1:
        parser.error("envs, batch and iterations must be positive")
    for path in (args.model, args.library, args.resume):
        if path is not None and not path.is_file():
            parser.error(f"missing input: {path}")
    if args.library.suffix != ".pt":
        parser.error("expected a compact K1 .pt library")

    from supermimic.config import TrainConfig
    from supermimic.training.loop import Trainer

    cfg = TrainConfig(run_name=args.run_name)
    cfg.env.robot = "k1"
    cfg.env.model_xml = args.model.resolve()
    cfg.env.num_envs = args.envs
    cfg.env.anchor_obs = False
    cfg.data.library = args.library.resolve()
    cfg.policy_trainer.batch_size = args.batch
    cfg.schedule.total_iterations = args.iterations
    cfg.schedule.log_interval = 50
    cfg.schedule.checkpoint_interval = 500
    cfg.resume = args.resume
    trainer = Trainer(cfg)
    try:
        if (cfg.policy.num_joints, cfg.policy.goal_dim) != (22, 540):
            raise ValueError("Expected a 22-joint K1 with a 540-D goal")
        trainer.run()
    finally:
        trainer.env.close()
        if trainer.writer is not None:
            trainer.writer.close()


if __name__ == "__main__":
    main()
