#!/usr/bin/env python3
"""
Train a locomotion policy for the Alpha 1S in Isaac Lab.

Usage (from the IsaacLab conda env):
  python train_alpha1s.py --task Alpha1S-Walk-v0 --num_envs 4096 --headless

This script is a thin wrapper that:
  1. Registers the Alpha1S envs (importing __init__.py)
  2. Delegates to Isaac Lab's standard RSL-RL or rl_games training loop
"""

import argparse
import sys
import os

# Add parent to path so the env registration import works
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# ── Register envs ──
import isaac_lab_env  # noqa: F401  — triggers gym.register()


def main():
    parser = argparse.ArgumentParser(description="Train Alpha 1S locomotion policy")
    parser.add_argument("--task", type=str, default="Alpha1S-Walk-v0",
                        choices=["Alpha1S-Walk-v0", "Alpha1S-Stand-v0"])
    parser.add_argument("--num_envs", type=int, default=4096)
    parser.add_argument("--max_iterations", type=int, default=1000)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--checkpoint", type=str, default=None,
                        help="Path to checkpoint to resume from")
    args = parser.parse_args()

    # Isaac Lab's CLI training — adapt to your RL library
    # Option A: RSL-RL (recommended for locomotion)
    try:
        from omni.isaac.lab_tasks.utils import parse_env_cfg
        from omni.isaac.lab_tasks.utils.wrappers.rsl_rl import (
            RslRlOnPolicyRunnerCfg,
            RslRlVecEnvWrapper,
        )
        from rsl_rl.runners import OnPolicyRunner

        print(f"[Alpha1S] Training {args.task} with RSL-RL, {args.num_envs} envs")

        env_cfg = parse_env_cfg(args.task, num_envs=args.num_envs)
        env = RslRlVecEnvWrapper(env_cfg)

        runner_cfg = RslRlOnPolicyRunnerCfg(
            max_iterations=args.max_iterations,
            save_interval=100,
            log_interval=10,
        )
        runner = OnPolicyRunner(env, runner_cfg, device="cuda:0")

        if args.checkpoint:
            runner.load(args.checkpoint)

        runner.learn()

    except ImportError:
        # Option B: Fall back to stable-baselines3
        print("[Alpha1S] RSL-RL not found, falling back to SB3 PPO")
        import gymnasium as gym
        from stable_baselines3 import PPO

        env = gym.make(args.task, num_envs=args.num_envs)
        model = PPO("MlpPolicy", env, verbose=1, device="cuda")

        if args.checkpoint:
            model = PPO.load(args.checkpoint, env=env)

        model.learn(total_timesteps=args.max_iterations * args.num_envs)
        model.save("alpha1s_walk_policy")
        print("[Alpha1S] Policy saved to alpha1s_walk_policy.zip")


if __name__ == "__main__":
    main()
