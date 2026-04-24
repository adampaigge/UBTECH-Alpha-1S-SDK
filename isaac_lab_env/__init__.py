"""
Gymnasium registration for Alpha 1S Isaac Lab environments.

After importing this module, envs are available via:
    import gymnasium as gym
    env = gym.make("Alpha1S-Walk-v0", num_envs=1024)
"""

import gymnasium as gym

from .alpha1s_env_cfg import Alpha1SEnvCfg


# ── Walking / locomotion ───────────────────────────────────────────

gym.register(
    id="Alpha1S-Walk-v0",
    entry_point="omni.isaac.lab.envs:ManagerBasedRLEnv",
    kwargs={
        "env_cfg_entry_point": f"{__name__}:Alpha1SEnvCfg",
    },
    disable_env_checker=True,
)

# ── Standing / balance ─────────────────────────────────────────────
# Same config but shorter episode, more weight on alive reward

class Alpha1SStandCfg(Alpha1SEnvCfg):
    episode_length_s = 5.0

    def __post_init__(self):
        super().__post_init__()
        self.rewards.alive.weight = 3.0
        self.rewards.joint_deviation.weight = -0.3


gym.register(
    id="Alpha1S-Stand-v0",
    entry_point="omni.isaac.lab.envs:ManagerBasedRLEnv",
    kwargs={
        "env_cfg_entry_point": f"{__name__}:Alpha1SStandCfg",
    },
    disable_env_checker=True,
)
