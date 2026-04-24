"""
Alpha 1S USB Serial transport.

The PC programming software connects via USB using STM32 CDC
Virtual COM Port driver (same STM32F103 MCU).

USB device IDs (from g_devidarr in UBXRobotController.dll):
  VID=0x0483  PID=0x5740  — standard STM32 CDC (Alpha 1S)
  VID=0x0483  PID=0x5750  — alternate (possibly Alpha 1 Pro)

Device name on Linux: /dev/ttyACM0
Baud rate: 115200 (primary), also 57600/38400/19200 in some modes

Wire protocol is IDENTICAL to Bluetooth — same FB BF ... ED frame format.
The CRobotCmd class in the DLL uses the same GetChkSum() for both paths;
IsBlueToothCmd() only switches the transport, not the framing.
"""

from __future__ import annotations

import asyncio
import glob
import logging
import os
import re
from typing import Optional

from .protocol import find_frames
from .transport import TransportBase

logger = logging.getLogger(__name__)

# USB device identification
STM32_VID = 0x0483
STM32_PID_ALPHA1S = 0x5740
STM32_PID_ALPHA1P = 0x5750
DEFAULT_BAUD = 115200

# Firmware version prefixes (used for device identification)
FW_PREFIX_ALPHA1S = "alpha1s_v"
FW_PREFIX_ALPHA1_V2 = "alpha1_v2.0"
FW_PREFIX_ALPHA1P = "alpha1p_v"


class USBSerialTransport(TransportBase):
    """
    USB Serial transport via pyserial.

    The Alpha 1S appears as an STM32 CDC Virtual COM Port when connected
    via the micro-USB programming cable on the back of the robot.

    Same wire protocol as Bluetooth — all cmd_* functions work unchanged.
    """

    RECV_SIZE = 1024

    def __init__(self, loop: Optional[asyncio.AbstractEventLoop] = None):
        super().__init__()
        self._serial = None
        self._loop = loop

    def _get_loop(self):
        if self._loop is None:
            self._loop = asyncio.get_running_loop()
        return self._loop

    async def connect(self, address: str, baud: int = DEFAULT_BAUD, **kwargs) -> None:
        """
        Connect to the robot via USB serial.

        Args:
            address: Serial port path, e.g. "/dev/ttyACM0" or "COM3"
            baud: Baud rate (default 115200)
        """
        import serial
        loop = self._get_loop()

        def _open():
            s = serial.Serial(address, baud, timeout=1.0)
            s.reset_input_buffer()
            s.reset_output_buffer()
            return s

        self._serial = await loop.run_in_executor(None, _open)
        logger.info("USB serial connected to %s @ %d baud", address, baud)

    async def disconnect(self) -> None:
        if self._serial and self._serial.is_open:
            self._serial.close()
            self._serial = None
            logger.info("USB serial disconnected")

    async def send(self, data: bytes) -> None:
        if not self._serial or not self._serial.is_open:
            raise ConnectionError("USB serial not connected")
        loop = self._get_loop()
        await loop.run_in_executor(None, self._serial.write, data)

    async def receive(self, timeout: float = 2.0) -> Optional[bytes]:
        if not self._serial or not self._serial.is_open:
            return None
        loop = self._get_loop()
        self._serial.timeout = timeout
        try:
            data = await loop.run_in_executor(None, self._serial.read, self.RECV_SIZE)
            return data if data else None
        except Exception:
            return None

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    @classmethod
    def find_ports(cls) -> list[str]:
        """
        Auto-detect Alpha 1S USB serial ports.

        Looks for STM32 CDC devices (VID 0x0483, PID 0x5740 or 0x5750).
        Falls back to scanning /dev/ttyACM* on Linux.
        """
        ports = []

        try:
            import serial.tools.list_ports
            for port in serial.tools.list_ports.comports():
                if port.vid == STM32_VID and port.pid in (STM32_PID_ALPHA1S, STM32_PID_ALPHA1P):
                    ports.append(port.device)
                elif port.description and "STMicroelectronics" in port.description:
                    ports.append(port.device)
        except ImportError:
            # Fallback: scan for ttyACM devices on Linux
            if os.path.exists("/dev"):
                ports = sorted(glob.glob("/dev/ttyACM*"))

        return ports
