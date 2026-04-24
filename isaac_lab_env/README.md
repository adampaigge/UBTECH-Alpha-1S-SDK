"""
Isaac Lab environment for UBTECH Alpha 1S.

This provides a gymnasium-compatible RL environment wrapping the Alpha 1S
URDF in Isaac Sim's GPU-accelerated physics.  Designed for locomotion
policy training (walk, balance, stand-up).

Requires: Isaac Lab (formerly Isaac Gym → Isaac Sim → Isaac Lab)
  pip install isaacsim-rl isaacsim-robot-lab  (or whatever the current install is)
  See: https://isaac-sim.github.io/IsaacLab/

Architecture:
  alpha1s_env_cfg.py   — Articulation + Scene + Env config dataclasses
  alpha1s_env.py       — The actual ManagerBasedRLEnv subclass
  rewards.py           — Reward terms
  __init__.py          — Gym registration
"""
