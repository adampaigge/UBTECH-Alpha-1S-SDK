"""
alpha1s_sdk — Reverse-engineered Python SDK for the UBTECH Alpha 1S robot.

Sources:
  - Alpha1 Series Bluetooth Communication Protocol V20151215 (official PDF)
  - Alpha1sPC_programming.exe v2.2 (Inno Setup / Delphi, extracted & analysed)
  - freedoom16/alpha-1s, alpha-hacks/alpha-bluetooth, Super169/UBTech

Transports:
  - Bluetooth Classic RFCOMM (port 6)
  - BLE GATT (Alpha 1 Pro / newer firmware)
  - USB Serial (STM32 CDC VCP, VID=0x0483 PID=0x5740/0x5750)

All three transports use the same wire protocol (FB BF ... ED frames).
"""

from .protocol import (
    Cmd,
    HOME_POSE,
    NUM_SERVOS,
    ServoIndex,
    build_frame,
    cmd_handshake,
    cmd_heartbeat,
    cmd_multi_servo,
    cmd_read_all_angles,
    cmd_read_battery,
    cmd_single_servo,
    cmd_servo_power_off,
    parse_frame,
)
from .robot import Alpha1S
from .transport import BLETransport, RFCOMMTransport, TransportBase
from .usb_transport import USBSerialTransport
from .action_file import (
    ActionFile,
    Keyframe,
    create_action,
    parse_abc,
    write_abc,
)

__all__ = [
    # Robot client
    "Alpha1S",
    # Transports
    "BLETransport",
    "RFCOMMTransport",
    "TransportBase",
    "USBSerialTransport",
    # Protocol
    "Cmd",
    "HOME_POSE",
    "NUM_SERVOS",
    "ServoIndex",
    "build_frame",
    "cmd_handshake",
    "cmd_heartbeat",
    "cmd_multi_servo",
    "cmd_read_all_angles",
    "cmd_read_battery",
    "cmd_single_servo",
    "cmd_servo_power_off",
    "parse_frame",
    # Action files
    "ActionFile",
    "Keyframe",
    "create_action",
    "parse_abc",
    "write_abc",
]
