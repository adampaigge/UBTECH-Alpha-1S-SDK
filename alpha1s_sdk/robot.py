"""
Alpha 1S high-level robot client.

Usage:
    robot = Alpha1S()
    await robot.connect("AA:BB:CC:DD:EE:FF")
    await robot.set_pose([90]*16)
    state = await robot.read_angles()
    await robot.go_home()
    await robot.disconnect()
"""

from __future__ import annotations

import asyncio
import logging
from typing import Optional

from .protocol import (
    NUM_SERVOS,
    HOME_POSE,
    BatteryState,
    Cmd,
    cmd_handshake,
    cmd_heartbeat,
    cmd_multi_servo,
    cmd_play_stop,
    cmd_read_all_angles,
    cmd_read_battery,
    cmd_read_hw_version,
    cmd_read_sw_version,
    cmd_servo_led,
    cmd_servo_power_off,
    cmd_single_servo,
    parse_angle_readback,
    parse_frame,
)
from .transport import RFCOMMTransport, TransportBase

logger = logging.getLogger(__name__)


class Alpha1S:
    """
    High-level async interface to a UBTECH Alpha 1S robot.
    Designed to be consumed by ROS 2 nodes, Isaac Lab envs, or standalone scripts.
    """

    def __init__(self, transport: Optional[TransportBase] = None):
        self._transport = transport or RFCOMMTransport()
        self._heartbeat_task: Optional[asyncio.Task] = None
        self._current_angles: list[int] = list(HOME_POSE)

    # ── Connection lifecycle ────────────────────────────────────────

    async def connect(self, address: str, **kwargs) -> str:
        """
        Connect to the robot and perform handshake.
        Returns the BT device name string from the handshake response.
        """
        await self._transport.connect(address, **kwargs)
        result = await self._transport.send_and_receive(cmd_handshake(), timeout=5.0)
        name = ""
        if result:
            cmd, params = result
            if cmd == Cmd.HANDSHAKE:
                name = params.decode("ascii", errors="replace")
        logger.info("Handshake complete: %s", name)
        self._start_heartbeat()
        return name

    async def disconnect(self) -> None:
        self._stop_heartbeat()
        await self._transport.disconnect()

    @property
    def is_connected(self) -> bool:
        return self._transport.is_connected

    # ── Heartbeat ───────────────────────────────────────────────────

    def _start_heartbeat(self, interval: float = 5.0):
        async def _loop():
            while self._transport.is_connected:
                try:
                    await self._transport.send(cmd_heartbeat())
                except Exception:
                    break
                await asyncio.sleep(interval)

        self._heartbeat_task = asyncio.create_task(_loop())

    def _stop_heartbeat(self):
        if self._heartbeat_task and not self._heartbeat_task.done():
            self._heartbeat_task.cancel()

    # ── Servo control ───────────────────────────────────────────────

    async def set_servo(
        self, servo_id: int, angle: int, run_time: int = 50, frame_interval: int = 50
    ) -> Optional[int]:
        """Move a single servo. Returns status code or None on timeout."""
        frame = cmd_single_servo(servo_id, angle, run_time, frame_interval)
        result = await self._transport.send_and_receive(frame)
        if result:
            _, params = result
            self._current_angles[servo_id - 1] = angle
            return params[1] if len(params) >= 2 else None
        return None

    async def set_pose(
        self, angles: list[int], run_time: int = 50, frame_interval: int = 50
    ) -> Optional[list[int]]:
        """
        Move all 16 servos simultaneously.
        Returns list of 16 status codes, or None on timeout.
        """
        frame = cmd_multi_servo(angles, run_time, frame_interval)
        result = await self._transport.send_and_receive(frame)
        if result:
            _, params = result
            self._current_angles = list(angles)
            return list(params[:NUM_SERVOS])
        return None

    async def go_home(self, run_time: int = 100) -> Optional[list[int]]:
        """Move to the neutral standing pose."""
        return await self.set_pose(HOME_POSE, run_time=run_time)

    async def power_off_servos(self) -> None:
        """Power off all servos (go limp)."""
        await self._transport.send(cmd_servo_power_off())

    async def set_servo_leds(self, on: bool) -> None:
        """Turn all servo indicator LEDs on or off."""
        await self._transport.send(cmd_servo_led(on))

    # ── Read-back ───────────────────────────────────────────────────

    async def read_angles(self) -> Optional[list[int]]:
        """
        Read current angles from all servos.
        NOTE: Per the protocol, servos must be powered off first.
        Returns list of 16 angles, or None on timeout.
        0xFF in a slot = no reply from that servo.
        0xFE = wrong servo ID.
        """
        result = await self._transport.send_and_receive(cmd_read_all_angles())
        if result:
            _, params = result
            angles = parse_angle_readback(params)
            self._current_angles = [
                a if a < 0xFE else self._current_angles[i]
                for i, a in enumerate(angles)
            ]
            return angles
        return None

    async def read_battery(self) -> Optional[BatteryState]:
        """Read battery voltage, charging state, and remaining capacity."""
        result = await self._transport.send_and_receive(cmd_read_battery())
        if result:
            _, params = result
            if len(params) >= 4:
                return BatteryState.from_params(params)
        return None

    async def read_sw_version(self) -> Optional[str]:
        result = await self._transport.send_and_receive(cmd_read_sw_version())
        if result:
            _, params = result
            return params.decode("ascii", errors="replace")
        return None

    async def read_hw_version(self) -> Optional[str]:
        result = await self._transport.send_and_receive(cmd_read_hw_version())
        if result:
            _, params = result
            return params.decode("ascii", errors="replace")
        return None

    # ── Playback ────────────────────────────────────────────────────

    async def stop(self) -> None:
        """Stop current action playback."""
        await self._transport.send(cmd_play_stop())

    # ── Property access ─────────────────────────────────────────────

    @property
    def current_angles(self) -> list[int]:
        """Last-known servo angles (from commands sent or read-back)."""
        return list(self._current_angles)

    @property
    def num_servos(self) -> int:
        return NUM_SERVOS
