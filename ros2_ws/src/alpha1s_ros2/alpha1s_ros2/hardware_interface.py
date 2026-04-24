"""
alpha1s_hardware_interface — ROS 2 node for UBTECH Alpha 1S.

Publishes:  /alpha1s/joint_states         (sensor_msgs/JointState)
            /alpha1s/battery_state         (sensor_msgs/BatteryState)

Subscribes: /alpha1s/joint_commands        (trajectory_msgs/JointTrajectory)
            /alpha1s/joint_group_command   (std_msgs/Float64MultiArray)  — raw 16 angles

Services:   /alpha1s/go_home              (std_srvs/Trigger)
            /alpha1s/power_off            (std_srvs/Trigger)
            /alpha1s/read_angles          (std_srvs/Trigger)

Parameters:
  bt_address         (string)  — MAC address e.g. "AA:BB:CC:DD:EE:FF"
  bt_transport       (string)  — "rfcomm" or "ble"
  publish_rate_hz    (double)  — joint state publish rate [default 20]
  heartbeat_sec      (double)  — heartbeat interval [default 5]
  servo_run_time     (int)     — default run_time param for multi-servo [default 50]
  frame_interval     (int)     — default frame_interval [default 50]
"""

from __future__ import annotations

import asyncio
import math
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import JointState, BatteryState as BatteryStateMsg
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

# SDK imports (installed as sibling package or via pip)
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from alpha1s_sdk.protocol import NUM_SERVOS, HOME_POSE, ServoIndex, ANGLE_MIN, ANGLE_MAX
from alpha1s_sdk.robot import Alpha1S
from alpha1s_sdk.transport import RFCOMMTransport, BLETransport


# ── Joint naming convention for URDF compatibility ──────────────────

JOINT_NAMES = [
    # CORRECTED mapping from Alpha1s_2.xml (UBTECH 3D model config)
    "r_shoulder_joint",    # servo 1  — R arm
    "r_upper_arm_joint",   # servo 2  — R arm
    "r_forearm_joint",     # servo 3  — R arm
    "l_shoulder_joint",    # servo 4  — L arm
    "l_upper_arm_joint",   # servo 5  — L arm
    "l_forearm_joint",     # servo 6  — L arm
    "r_hip_yaw_joint",     # servo 7  — R leg
    "r_hip_roll_joint",    # servo 8  — R leg
    "r_hip_pitch_joint",   # servo 9  — R leg
    "r_knee_joint",        # servo 10 — R leg
    "r_ankle_joint",       # servo 11 — R leg
    "l_hip_yaw_joint",     # servo 12 — L leg
    "l_hip_roll_joint",    # servo 13 — L leg
    "l_hip_pitch_joint",   # servo 14 — L leg
    "l_knee_joint",        # servo 15 — L leg
    "l_ankle_joint",       # servo 16 — L leg
]


def degrees_to_radians(deg: float) -> float:
    return deg * math.pi / 180.0

def radians_to_degrees(rad: float) -> float:
    return rad * 180.0 / math.pi


class Alpha1SNode(Node):
    def __init__(self):
        super().__init__("alpha1s_driver")

        # ── Parameters ──
        self.declare_parameter("bt_address", "")
        self.declare_parameter("bt_transport", "rfcomm")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("heartbeat_sec", 5.0)
        self.declare_parameter("servo_run_time", 50)
        self.declare_parameter("frame_interval", 50)

        self._bt_address = self.get_parameter("bt_address").value
        self._bt_transport = self.get_parameter("bt_transport").value
        self._rate_hz = self.get_parameter("publish_rate_hz").value
        self._run_time = self.get_parameter("servo_run_time").value
        self._frame_interval = self.get_parameter("frame_interval").value

        # ── Robot client ──
        if self._bt_transport == "ble":
            transport = BLETransport()
        else:
            transport = RFCOMMTransport()
        self._robot = Alpha1S(transport)

        # ── Publishers ──
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._js_pub = self.create_publisher(JointState, "/alpha1s/joint_states", qos)
        self._bat_pub = self.create_publisher(BatteryStateMsg, "/alpha1s/battery_state", qos)

        # ── Subscribers ──
        self.create_subscription(
            Float64MultiArray,
            "/alpha1s/joint_group_command",
            self._on_joint_group_command,
            qos,
        )
        self.create_subscription(
            JointTrajectory,
            "/alpha1s/joint_commands",
            self._on_joint_trajectory,
            qos,
        )

        # ── Services ──
        self.create_service(Trigger, "/alpha1s/go_home", self._srv_go_home)
        self.create_service(Trigger, "/alpha1s/power_off", self._srv_power_off)
        self.create_service(Trigger, "/alpha1s/read_angles", self._srv_read_angles)

        # ── Async bridge ──
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_async_loop, daemon=True)
        self._thread.start()

        # ── Timers ──
        self._pub_timer = self.create_timer(1.0 / self._rate_hz, self._publish_joint_state)
        self._bat_timer = self.create_timer(10.0, self._publish_battery)

        # ── Connect ──
        if self._bt_address:
            self._run_coro(self._connect())
        else:
            self.get_logger().warn(
                "No bt_address set. Use: ros2 param set /alpha1s_driver bt_address <MAC>"
            )

    # ── Async event loop in background thread ───────────────────────

    def _run_async_loop(self):
        asyncio.set_event_loop(self._loop)
        self._loop.run_forever()

    def _run_coro(self, coro):
        """Schedule a coroutine on the background loop and return a Future."""
        return asyncio.run_coroutine_threadsafe(coro, self._loop)

    # ── Connection ──────────────────────────────────────────────────

    async def _connect(self):
        try:
            name = await self._robot.connect(self._bt_address)
            self.get_logger().info(f"Connected to Alpha 1S: {name}")
        except Exception as e:
            self.get_logger().error(f"Connection failed: {e}")

    # ── Publishers ──────────────────────────────────────────────────

    def _publish_joint_state(self):
        if not self._robot.is_connected:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        # Convert degrees (0-180) → radians (0-π)
        msg.position = [degrees_to_radians(a) for a in self._robot.current_angles]
        msg.velocity = []
        msg.effort = []
        self._js_pub.publish(msg)

    def _publish_battery(self):
        if not self._robot.is_connected:
            return
        future = self._run_coro(self._robot.read_battery())
        try:
            bat = future.result(timeout=3.0)
        except Exception:
            return
        if bat is None:
            return
        msg = BatteryStateMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = bat.voltage_mv / 1000.0
        msg.percentage = bat.capacity_pct / 100.0
        msg.power_supply_status = (
            BatteryStateMsg.POWER_SUPPLY_STATUS_CHARGING
            if bat.charging == 0x01
            else BatteryStateMsg.POWER_SUPPLY_STATUS_DISCHARGING
        )
        self._bat_pub.publish(msg)

    # ── Subscribers ─────────────────────────────────────────────────

    def _on_joint_group_command(self, msg: Float64MultiArray):
        """Direct angle command — expects 16 floats in radians."""
        if len(msg.data) != NUM_SERVOS:
            self.get_logger().warn(f"Expected {NUM_SERVOS} values, got {len(msg.data)}")
            return
        angles = [
            int(max(ANGLE_MIN, min(ANGLE_MAX, radians_to_degrees(r))))
            for r in msg.data
        ]
        self._run_coro(
            self._robot.set_pose(angles, self._run_time, self._frame_interval)
        )

    def _on_joint_trajectory(self, msg: JointTrajectory):
        """
        Process a JointTrajectory message — executes each point sequentially.
        Maps joint names to servo indices.
        """
        if not msg.points:
            return

        async def _exec():
            name_to_idx = {n: i for i, n in enumerate(JOINT_NAMES)}
            for point in msg.points:
                angles = list(self._robot.current_angles)
                for j, jname in enumerate(msg.joint_names):
                    if jname in name_to_idx and j < len(point.positions):
                        idx = name_to_idx[jname]
                        angles[idx] = int(max(ANGLE_MIN, min(ANGLE_MAX,
                            radians_to_degrees(point.positions[j]))))
                # Use time_from_start to derive run_time if available
                dur_ms = int(point.time_from_start.sec * 1000 +
                             point.time_from_start.nanosec / 1e6)
                rt = max(1, min(255, dur_ms // 20))  # ~20ms ticks
                await self._robot.set_pose(angles, run_time=rt)
                if dur_ms > 0:
                    await asyncio.sleep(dur_ms / 1000.0)

        self._run_coro(_exec())

    # ── Services ────────────────────────────────────────────────────

    def _srv_go_home(self, request, response):
        future = self._run_coro(self._robot.go_home())
        try:
            result = future.result(timeout=5.0)
            response.success = result is not None
            response.message = "Home pose sent" if response.success else "Failed"
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    def _srv_power_off(self, request, response):
        future = self._run_coro(self._robot.power_off_servos())
        try:
            future.result(timeout=3.0)
            response.success = True
            response.message = "Servos powered off"
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    def _srv_read_angles(self, request, response):
        future = self._run_coro(self._robot.read_angles())
        try:
            angles = future.result(timeout=3.0)
            response.success = angles is not None
            response.message = str(angles) if angles else "Read failed"
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    # ── Cleanup ─────────────────────────────────────────────────────

    def destroy_node(self):
        if self._robot.is_connected:
            self._run_coro(self._robot.disconnect())
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Alpha1SNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
