"""
ros2_control SystemInterface for the Alpha 1S.

This lets you use standard ros2_control controllers (joint_trajectory_controller,
forward_command_controller, etc.) instead of the custom topic interface.

Hardware config (in your URDF or controller_manager.yaml):

  <ros2_control name="alpha1s_system" type="system">
    <hardware>
      <plugin>alpha1s_ros2/Alpha1SSystemInterface</plugin>
      <param name="bt_address">AA:BB:CC:DD:EE:FF</param>
      <param name="bt_transport">rfcomm</param>
    </hardware>
    <joint name="r_shoulder_joint">
      <command_interface name="position"/>
      <state_interface name="position"/>
    </joint>
    <!-- ... repeat for all 16 joints ... -->
  </ros2_control>
"""

from __future__ import annotations

import asyncio
import math
import threading
from typing import Optional

from rclpy.node import Node

# ros2_control interfaces
from hardware_interface import (
    HardwareInfo,
    SystemInterface,
    return_type,
    CallbackReturn,
)

import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from alpha1s_sdk.protocol import NUM_SERVOS, HOME_POSE, ANGLE_MIN, ANGLE_MAX
from alpha1s_sdk.robot import Alpha1S
from alpha1s_sdk.transport import RFCOMMTransport, BLETransport


JOINT_NAMES = [
    "r_shoulder_joint", "r_upper_arm_joint", "r_lower_arm_joint",
    "r_hip_yaw_joint", "r_hip_roll_joint", "r_hip_pitch_joint",
    "r_knee_joint", "r_ankle_joint",
    "l_hip_yaw_joint", "l_hip_roll_joint", "l_hip_pitch_joint",
    "l_knee_joint", "l_ankle_joint",
    "l_shoulder_joint", "l_upper_arm_joint", "l_lower_arm_joint",
]


class Alpha1SSystemInterface(SystemInterface):
    """
    ros2_control SystemInterface for the UBTECH Alpha 1S.

    Exposes 16 position command/state interfaces.
    Commands are in radians (0 to π), matching the URDF joint limits.
    """

    def on_init(self, info: HardwareInfo) -> CallbackReturn:
        """Parse hardware params from URDF <ros2_control> tag."""
        if super().on_init(info) != CallbackReturn.SUCCESS:
            return CallbackReturn.ERROR

        self._bt_address = info.hardware_parameters.get("bt_address", "")
        self._bt_transport = info.hardware_parameters.get("bt_transport", "rfcomm")

        # State storage
        self._hw_positions = [math.pi / 2.0] * NUM_SERVOS  # radians, default home
        self._hw_commands = [math.pi / 2.0] * NUM_SERVOS

        # Robot client
        if self._bt_transport == "ble":
            transport = BLETransport()
        else:
            transport = RFCOMMTransport()
        self._robot = Alpha1S(transport)

        # Async event loop in background thread
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._thread.start()

        return CallbackReturn.SUCCESS

    def on_configure(self, previous_state) -> CallbackReturn:
        """Connect to the robot."""
        if not self._bt_address:
            return CallbackReturn.ERROR

        future = asyncio.run_coroutine_threadsafe(
            self._robot.connect(self._bt_address), self._loop
        )
        try:
            future.result(timeout=10.0)
        except Exception:
            return CallbackReturn.ERROR

        return CallbackReturn.SUCCESS

    def on_activate(self, previous_state) -> CallbackReturn:
        """Send home pose on activation."""
        future = asyncio.run_coroutine_threadsafe(
            self._robot.go_home(run_time=100), self._loop
        )
        try:
            future.result(timeout=5.0)
        except Exception:
            pass
        return CallbackReturn.SUCCESS

    def on_deactivate(self, previous_state) -> CallbackReturn:
        """Power off servos on deactivation."""
        future = asyncio.run_coroutine_threadsafe(
            self._robot.power_off_servos(), self._loop
        )
        try:
            future.result(timeout=3.0)
        except Exception:
            pass
        return CallbackReturn.SUCCESS

    def on_cleanup(self, previous_state) -> CallbackReturn:
        """Disconnect."""
        future = asyncio.run_coroutine_threadsafe(
            self._robot.disconnect(), self._loop
        )
        try:
            future.result(timeout=3.0)
        except Exception:
            pass
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=2.0)
        return CallbackReturn.SUCCESS

    # ── ros2_control read/write cycle ───────────────────────────

    def export_state_interfaces(self):
        """Export position state for each joint."""
        from hardware_interface import StateInterface
        interfaces = []
        for i, name in enumerate(JOINT_NAMES):
            interfaces.append(
                StateInterface(name, "position", lambda idx=i: self._hw_positions[idx])
            )
        return interfaces

    def export_command_interfaces(self):
        """Export position command for each joint."""
        from hardware_interface import CommandInterface
        interfaces = []
        for i, name in enumerate(JOINT_NAMES):
            interfaces.append(
                CommandInterface(
                    name, "position",
                    lambda val, idx=i: self._set_cmd(idx, val),
                    lambda idx=i: self._hw_commands[idx],
                )
            )
        return interfaces

    def _set_cmd(self, idx: int, val: float):
        self._hw_commands[idx] = val

    def read(self, time, period) -> return_type:
        """
        Read current state from the robot.
        Since we can't read angles while servos are powered, we use
        the last-sent commands as the state (position tracking).
        """
        self._hw_positions = list(self._hw_commands)
        return return_type.OK

    def write(self, time, period) -> return_type:
        """
        Write commanded positions to the robot.
        Converts radians → degrees and sends via BT.
        """
        angles_deg = [
            int(max(ANGLE_MIN, min(ANGLE_MAX, cmd * 180.0 / math.pi)))
            for cmd in self._hw_commands
        ]

        future = asyncio.run_coroutine_threadsafe(
            self._robot.set_pose(angles_deg, run_time=50, frame_interval=50),
            self._loop,
        )
        # Non-blocking: don't wait for BT response in the control loop
        # The future will complete asynchronously
        return return_type.OK
