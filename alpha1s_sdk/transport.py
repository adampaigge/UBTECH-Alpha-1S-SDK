"""
Alpha 1S Bluetooth transport layer.

The Alpha 1S uses Bluetooth Classic RFCOMM on port 6.
Device name pattern: "Alpha1_XXXX" (last 4 hex of MAC).

Two backends:
  - RFCOMMTransport : classic BT via PyBluez (what the original code uses)
  - BLETransport    : BLE via bleak (for BLE-capable Alpha 1 Pro / newer FW)

Both expose the same async interface so the ROS 2 node can swap freely.
"""

from __future__ import annotations

import asyncio
import logging
from abc import ABC, abstractmethod
from typing import Callable, Optional

from .protocol import find_frames

logger = logging.getLogger(__name__)


class TransportBase(ABC):
    """Abstract async transport for Alpha 1S wire frames."""

    def __init__(self):
        self._on_frame: Optional[Callable[[int, bytes], None]] = None

    def set_frame_callback(self, cb: Callable[[int, bytes], None]):
        """Register callback(cmd, params) for every received frame."""
        self._on_frame = cb

    @abstractmethod
    async def connect(self, address: str, **kwargs) -> None: ...

    @abstractmethod
    async def disconnect(self) -> None: ...

    @abstractmethod
    async def send(self, data: bytes) -> None: ...

    @abstractmethod
    async def receive(self, timeout: float = 2.0) -> Optional[bytes]: ...

    @property
    @abstractmethod
    def is_connected(self) -> bool: ...

    async def send_and_receive(self, data: bytes, timeout: float = 2.0) -> Optional[tuple[int, bytes]]:
        """Send a frame and wait for the first response frame."""
        await self.send(data)
        raw = await self.receive(timeout)
        if raw is None:
            return None
        frames = find_frames(raw)
        return frames[0] if frames else None


class RFCOMMTransport(TransportBase):
    """
    Classic Bluetooth RFCOMM transport.
    Uses PyBluez (pybluez or pybluez2). Blocking I/O run in executor.
    """

    RFCOMM_PORT = 6
    RECV_SIZE   = 1024

    def __init__(self, loop: Optional[asyncio.AbstractEventLoop] = None):
        super().__init__()
        self._sock = None
        self._loop = loop

    def _get_loop(self):
        if self._loop is None:
            self._loop = asyncio.get_running_loop()
        return self._loop

    async def connect(self, address: str, port: int = RFCOMM_PORT, **kwargs) -> None:
        import bluetooth as bt
        loop = self._get_loop()

        sock = bt.BluetoothSocket(bt.RFCOMM)
        sock.settimeout(10.0)
        await loop.run_in_executor(None, sock.connect, (address, port))
        self._sock = sock
        logger.info("RFCOMM connected to %s port %d", address, port)

    async def disconnect(self) -> None:
        if self._sock:
            self._sock.close()
            self._sock = None
            logger.info("RFCOMM disconnected")

    async def send(self, data: bytes) -> None:
        if not self._sock:
            raise ConnectionError("Not connected")
        loop = self._get_loop()
        await loop.run_in_executor(None, self._sock.send, data)

    async def receive(self, timeout: float = 2.0) -> Optional[bytes]:
        if not self._sock:
            return None
        loop = self._get_loop()
        self._sock.settimeout(timeout)
        try:
            data = await loop.run_in_executor(None, self._sock.recv, self.RECV_SIZE)
            return data if data else None
        except Exception:
            return None

    @property
    def is_connected(self) -> bool:
        return self._sock is not None

    @classmethod
    async def discover(cls, name_prefix: str = "Alpha1_", timeout: float = 10.0) -> list[tuple[str, str]]:
        """Scan for Alpha 1S robots. Returns [(address, name), ...]."""
        import bluetooth as bt
        loop = asyncio.get_running_loop()
        devices = await loop.run_in_executor(
            None, lambda: bt.discover_devices(duration=int(timeout), lookup_names=True)
        )
        return [(addr, name) for addr, name in devices if name and name.startswith(name_prefix)]


class BLETransport(TransportBase):
    """
    BLE transport via bleak.
    For Alpha 1 Pro or newer firmware with BLE GATT.
    You'll need to find the correct characteristic UUIDs for your device.
    """

    # Default UUIDs — these may need adjusting per hardware revision
    SERVICE_UUID    = "0000ffe0-0000-1000-8000-00805f9b34fb"
    TX_CHAR_UUID    = "0000ffe1-0000-1000-8000-00805f9b34fb"  # write to robot
    RX_CHAR_UUID    = "0000ffe1-0000-1000-8000-00805f9b34fb"  # notify from robot

    def __init__(self):
        super().__init__()
        self._client = None
        self._rx_buffer = bytearray()
        self._rx_event = asyncio.Event()

    def _notification_handler(self, sender, data: bytearray):
        self._rx_buffer.extend(data)
        self._rx_event.set()
        # Parse and dispatch any complete frames
        if self._on_frame:
            frames = find_frames(bytes(self._rx_buffer))
            for cmd, params in frames:
                self._on_frame(cmd, params)

    async def connect(self, address: str, **kwargs) -> None:
        from bleak import BleakClient
        self._client = BleakClient(address)
        await self._client.connect()
        await self._client.start_notify(self.RX_CHAR_UUID, self._notification_handler)
        logger.info("BLE connected to %s", address)

    async def disconnect(self) -> None:
        if self._client and self._client.is_connected:
            await self._client.stop_notify(self.RX_CHAR_UUID)
            await self._client.disconnect()
            self._client = None
            logger.info("BLE disconnected")

    async def send(self, data: bytes) -> None:
        if not self._client or not self._client.is_connected:
            raise ConnectionError("BLE not connected")
        # BLE may need chunking for MTU, but Alpha frames are small
        await self._client.write_gatt_char(self.TX_CHAR_UUID, data, response=False)

    async def receive(self, timeout: float = 2.0) -> Optional[bytes]:
        self._rx_event.clear()
        try:
            await asyncio.wait_for(self._rx_event.wait(), timeout)
        except asyncio.TimeoutError:
            return None
        data = bytes(self._rx_buffer)
        self._rx_buffer.clear()
        return data

    @property
    def is_connected(self) -> bool:
        return self._client is not None and self._client.is_connected

    @classmethod
    async def discover(cls, name_prefix: str = "Alpha1_", timeout: float = 10.0) -> list[tuple[str, str]]:
        """Scan for BLE devices matching the Alpha name pattern."""
        from bleak import BleakScanner
        devices = await BleakScanner.discover(timeout=timeout)
        return [
            (d.address, d.name or "")
            for d in devices
            if d.name and d.name.startswith(name_prefix)
        ]
