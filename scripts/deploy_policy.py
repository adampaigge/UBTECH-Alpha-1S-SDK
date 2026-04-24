#!/usr/bin/env python3
"""
Sim-to-Real deployment: run a trained Isaac Lab policy on the real Alpha 1S.

Loads a checkpoint from training, reads joint state from the robot (or
infers from last-sent commands), runs the policy, and sends actions
to the real hardware via Bluetooth.

Usage:
  python deploy_policy.py --address AA:BB:CC:DD:EE:FF --policy alpha1s_walk_policy.zip

Safety:
  - Starts with robot in home pose
  - Clamps all output angles to [20, 160] degrees (safe sub-range)
  - Runs at 30 Hz (matching training decimation)
  - Ctrl+C returns to home and powers off
"""

import argparse
import asyncio
import math
import signal
import sys
import os
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from alpha1s_sdk import Alpha1S, HOME_POSE, NUM_SERVOS

# Safe operating range (degrees) — don't slam into mechanical stops
SAFE_MIN = 20
SAFE_MAX = 160
CONTROL_HZ = 30.0


def load_policy(path: str):
    """Load a trained policy. Supports SB3 .zip or RSL-RL checkpoint."""
    if path.endswith(".zip"):
        from stable_baselines3 import PPO
        model = PPO.load(path)
        return lambda obs: model.predict(obs, deterministic=True)[0]
    else:
        # RSL-RL checkpoint
        import torch
        checkpoint = torch.load(path, map_location="cpu")
        # You'll need to reconstruct the actor network here
        # This is a placeholder — adapt to your network architecture
        raise NotImplementedError(
            "RSL-RL checkpoint loading requires matching the training network arch. "
            "Export as ONNX or TorchScript for easier deployment."
        )


def angles_to_obs(angles_deg: list[int]) -> np.ndarray:
    """
    Convert 16 servo angles (degrees) to the observation vector
    matching the Isaac Lab env format.
    """
    # Normalise angles: 0-180° → -1 to +1 (with 90° = 0)
    pos = np.array([(a - 90.0) / 90.0 for a in angles_deg], dtype=np.float32)

    # Velocities unknown from real hardware, assume zero
    vel = np.zeros(NUM_SERVOS, dtype=np.float32)

    # Base angular velocity — would need an IMU for real values
    base_ang_vel = np.zeros(3, dtype=np.float32)

    # Projected gravity — assume upright
    proj_grav = np.array([0.0, 0.0, -1.0], dtype=np.float32)

    # Last action — use zeros on first step
    last_action = np.zeros(NUM_SERVOS, dtype=np.float32)

    return np.concatenate([pos, vel, base_ang_vel, proj_grav, last_action])


def action_to_angles(action: np.ndarray, current_angles: list[int]) -> list[int]:
    """
    Convert policy output (normalised deltas or absolute positions)
    to servo angles in degrees, clamped to safe range.
    """
    # Assuming action is position targets in [-1, 1] around neutral
    target_deg = [int(90.0 + a * 90.0) for a in action[:NUM_SERVOS]]
    return [max(SAFE_MIN, min(SAFE_MAX, a)) for a in target_deg]


async def run_policy(address: str, policy_path: str):
    policy = load_policy(policy_path)
    robot = Alpha1S()

    # Graceful shutdown
    shutdown = asyncio.Event()

    def _signal_handler(*_):
        print("\n[deploy] Ctrl+C — returning home...")
        shutdown.set()

    signal.signal(signal.SIGINT, _signal_handler)

    print(f"[deploy] Connecting to {address}...")
    await robot.connect(address)
    print("[deploy] Going home first...")
    await robot.go_home(run_time=100)
    await asyncio.sleep(2.0)

    print(f"[deploy] Running policy at {CONTROL_HZ} Hz. Press Ctrl+C to stop.")
    dt = 1.0 / CONTROL_HZ

    while not shutdown.is_set():
        t0 = time.monotonic()

        obs = angles_to_obs(robot.current_angles)
        action = policy(obs)
        target_angles = action_to_angles(action, robot.current_angles)

        await robot.set_pose(target_angles, run_time=max(1, int(dt * 50)))

        elapsed = time.monotonic() - t0
        sleep_time = dt - elapsed
        if sleep_time > 0:
            await asyncio.sleep(sleep_time)

    # Clean shutdown
    print("[deploy] Returning to home pose...")
    await robot.go_home(run_time=100)
    await asyncio.sleep(2.0)
    await robot.power_off_servos()
    await robot.disconnect()
    print("[deploy] Done.")


def main():
    parser = argparse.ArgumentParser(description="Deploy trained policy to real Alpha 1S")
    parser.add_argument("--address", required=True, help="BT MAC address")
    parser.add_argument("--policy", required=True, help="Path to trained policy checkpoint")
    args = parser.parse_args()
    asyncio.run(run_policy(args.address, args.policy))


if __name__ == "__main__":
    main()
