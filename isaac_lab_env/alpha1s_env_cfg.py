"""
Alpha 1S — Isaac Lab environment configuration.

Uses the ManagerBasedRLEnv pattern from Isaac Lab.
References:
  https://isaac-sim.github.io/IsaacLab/main/source/tutorials/
  03_envs/create_manager_rl_env.html
"""

from __future__ import annotations

import os
import math

# Isaac Lab imports — these resolve at runtime inside Isaac Sim's Python
import omni.isaac.lab.sim as sim_utils
from omni.isaac.lab.actuators import ImplicitActuatorCfg
from omni.isaac.lab.assets import ArticulationCfg
from omni.isaac.lab.envs import ManagerBasedRLEnvCfg
from omni.isaac.lab.managers import (
    EventTermCfg,
    ObservationGroupCfg,
    ObservationTermCfg,
    RewardTermCfg,
    SceneEntityCfg,
    TerminationTermCfg,
)
from omni.isaac.lab.scene import InteractiveSceneCfg
from omni.isaac.lab.terrains import TerrainImporterCfg
from omni.isaac.lab.utils import configclass

# Resolve URDF path relative to this file
_URDF_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "ros2_ws", "src", "alpha1s_ros2", "urdf", "alpha1s.urdf",
)

# ── Joint names (must match URDF) ──────────────────────────────────

ALL_JOINTS = [
    "r_shoulder_joint", "r_upper_arm_joint", "r_lower_arm_joint",
    "r_hip_yaw_joint", "r_hip_roll_joint", "r_hip_pitch_joint",
    "r_knee_joint", "r_ankle_joint",
    "l_hip_yaw_joint", "l_hip_roll_joint", "l_hip_pitch_joint",
    "l_knee_joint", "l_ankle_joint",
    "l_shoulder_joint", "l_upper_arm_joint", "l_lower_arm_joint",
]

LEG_JOINTS = [
    "r_hip_yaw_joint", "r_hip_roll_joint", "r_hip_pitch_joint",
    "r_knee_joint", "r_ankle_joint",
    "l_hip_yaw_joint", "l_hip_roll_joint", "l_hip_pitch_joint",
    "l_knee_joint", "l_ankle_joint",
]

ARM_JOINTS = [
    "r_shoulder_joint", "r_upper_arm_joint", "r_lower_arm_joint",
    "l_shoulder_joint", "l_upper_arm_joint", "l_lower_arm_joint",
]

# Neutral pose in radians (90° = π/2 for all servos)
NEUTRAL_POS = math.pi / 2.0


# ── Articulation config ────────────────────────────────────────────

@configclass
class Alpha1SArticulationCfg(ArticulationCfg):
    """Config for spawning the Alpha 1S robot."""

    spawn = sim_utils.UrdfFileCfg(
        asset_path=_URDF_PATH,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            max_depenetration_velocity=10.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=4,
            solver_velocity_iteration_count=0,
        ),
    )

    init_state = ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.25),  # spawn above ground (robot is ~0.4m tall)
        joint_pos={
            "r_shoulder_joint": 1.5708,  # 90°
            "r_upper_arm_joint": 1.5708,  # 90°
            "r_lower_arm_joint": 1.5708,  # 90°
            "r_hip_yaw_joint": 1.5708,  # 90°
            "r_hip_roll_joint": 1.5708,  # 90°
            "r_hip_pitch_joint": 1.5708,  # 90°
            "r_knee_joint": 1.5708,  # 90°
            "r_ankle_joint": 1.0472,  # 60°
            "l_hip_yaw_joint": 1.3265,  # 76°
            "l_hip_roll_joint": 1.9199,  # 110°
            "l_hip_pitch_joint": 1.5708,  # 90°
            "l_knee_joint": 1.5708,  # 90°
            "l_ankle_joint": 2.0944,  # 120°
            "l_shoulder_joint": 1.8151,  # 104°
            "l_upper_arm_joint": 1.2217,  # 70°
            "l_lower_arm_joint": 1.5708,  # 90°
        },
    )

    actuators = {
        "all_servos": ImplicitActuatorCfg(
            joint_names_expr=ALL_JOINTS,
            effort_limit=1.0,         # ~8 kg·cm ≈ 0.78 N·m ≈ rounded to 1.0
            velocity_limit=4.4,       # 0.24s/60° → ~4.4 rad/s
            stiffness=40.0,           # PD gains — tune to match UBT-12HC response
            damping=5.0,
        ),
    }


# ── Scene config ───────────────────────────────────────────────────

@configclass
class Alpha1SSceneCfg(InteractiveSceneCfg):
    """Scene: ground plane + Alpha 1S robot."""

    ground = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
    )

    robot: SceneEntityCfg = SceneEntityCfg(
        "robot",
        prim_path="/World/Robot",
        spawn=Alpha1SArticulationCfg(),
    )

    # Optional: dome light for visualisation
    light = sim_utils.DistantLightCfg(
        prim_path="/World/light",
        intensity=3000.0,
    )


# ── Observation, reward, termination terms ─────────────────────────
# These are string references to functions in rewards.py / built-in mdp terms.

@configclass
class ObservationsCfg:
    """Observation group config."""

    @configclass
    class PolicyCfg(ObservationGroupCfg):
        # Joint positions (normalised to [-1, 1] around neutral)
        joint_pos = ObservationTermCfg(
            func="omni.isaac.lab.envs.mdp:joint_pos_rel",
        )
        # Joint velocities
        joint_vel = ObservationTermCfg(
            func="omni.isaac.lab.envs.mdp:joint_vel_rel",
        )
        # Base angular velocity (gyro)
        base_ang_vel = ObservationTermCfg(
            func="omni.isaac.lab.envs.mdp:base_ang_vel",
        )
        # Projected gravity in body frame
        projected_gravity = ObservationTermCfg(
            func="omni.isaac.lab.envs.mdp:projected_gravity",
        )
        # Previous action
        last_action = ObservationTermCfg(
            func="omni.isaac.lab.envs.mdp:last_action",
        )

    policy: PolicyCfg = PolicyCfg()


@configclass
class RewardsCfg:
    """Reward terms for locomotion."""

    # Alive bonus — stay standing
    alive = RewardTermCfg(
        func="omni.isaac.lab.envs.mdp:is_alive",
        weight=1.0,
    )
    # Penalise falling (base height below threshold)
    termination_penalty = RewardTermCfg(
        func="omni.isaac.lab.envs.mdp:is_terminated",
        weight=-5.0,
    )
    # Forward velocity tracking
    lin_vel_z_penalty = RewardTermCfg(
        func="omni.isaac.lab.envs.mdp:lin_vel_z_l2",
        weight=-0.5,
    )
    # Penalise angular velocity (don't spin)
    ang_vel_xy_penalty = RewardTermCfg(
        func="omni.isaac.lab.envs.mdp:ang_vel_xy_l2",
        weight=-0.05,
    )
    # Penalise large torques
    action_rate = RewardTermCfg(
        func="omni.isaac.lab.envs.mdp:action_rate_l2",
        weight=-0.01,
    )
    # Joint deviation from default pose
    joint_deviation = RewardTermCfg(
        func="omni.isaac.lab.envs.mdp:joint_deviation_l1",
        weight=-0.1,
        params={"asset_cfg": SceneEntityCfg("robot")},
    )


@configclass
class TerminationsCfg:
    """Termination conditions."""

    # Time limit
    time_out = TerminationTermCfg(
        func="omni.isaac.lab.envs.mdp:time_out",
        time_out=True,
    )
    # Fall detection — base link below 0.1m
    base_height = TerminationTermCfg(
        func="omni.isaac.lab.envs.mdp:root_height_below_minimum",
        params={"minimum_height": 0.10},
    )


@configclass
class EventsCfg:
    """Domain randomisation events."""

    # Reset: randomise initial joint positions slightly
    reset_joint_pos = EventTermCfg(
        func="omni.isaac.lab.envs.mdp:reset_joints_by_offset",
        mode="reset",
        params={
            "position_range": (-0.1, 0.1),
            "velocity_range": (-0.1, 0.1),
        },
    )

    # Reset: randomise base position
    reset_base = EventTermCfg(
        func="omni.isaac.lab.envs.mdp:reset_root_state_uniform",
        mode="reset",
        params={
            "pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "yaw": (-3.14, 3.14)},
            "velocity_range": {},
        },
    )


# ── Top-level env config ───────────────────────────────────────────

@configclass
class Alpha1SEnvCfg(ManagerBasedRLEnvCfg):
    """Complete env config for Alpha 1S locomotion."""

    scene: Alpha1SSceneCfg = Alpha1SSceneCfg(num_envs=4096, env_spacing=2.0)
    observations: ObservationsCfg = ObservationsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventsCfg = EventsCfg()

    # Simulation parameters
    sim = sim_utils.SimulationCfg(
        dt=1.0 / 120.0,
        render_interval=2,
    )
    # RL parameters
    episode_length_s = 10.0
    decimation = 4  # control runs at 120/4 = 30 Hz

    def __post_init__(self):
        super().__post_init__()
        # Action space = 16 joints (all servos)
        self.num_actions = len(ALL_JOINTS)
        # Observation space computed automatically from obs terms
