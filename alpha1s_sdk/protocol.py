"""
UBTECH Alpha 1S Bluetooth Protocol SDK
=======================================
Derived from: "Alpha1 Series Bluetooth Communication Protocol V20151215"
               (Alpha1 Series Bluetooth communication protocol565212.pdf)

Wire format (BT ↔ DEV)
-----------------------
  Header(2B) + Length(1B) + Command(1B) + Params(nB) + CHECK(1B) + End(1B)

  Header  : 0xFB 0xBF  (fixed)
  Length   : total bytes of (Header + Length + Command + Params + CHECK)
  Command  : 1 byte
  Params   : ≥1 byte (0x00 default if semantically empty)
  CHECK    : (Length + Command + sum(Params)) & 0xFF
  End      : 0xED (fixed)

Servo count: M = 16  (protocol version field)
Servo IDs:  1–3  right arm, 4–13 legs, 14–16 left arm
Servo range: 0°–180°, UBT-12HC digital serial @ 115200 baud
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional


# ── Constants ───────────────────────────────────────────────────────

HEADER = b"\xfb\xbf"
TAIL   = b"\xed"
NUM_SERVOS = 16
ANGLE_MIN  = 0
ANGLE_MAX  = 180


# ── Command table — exactly as per the PDF ──────────────────────────

class Cmd(IntEnum):
    """
    Command bytes from Alpha1 Series BT Communication Protocol V20151215.
    Attribute key:  R = read, W = write, A = automatic report
    """
    # ── Info / playback ──
    HANDSHAKE              = 0x01  # R  → returns BT device name string
    ACTION_LIST_GET        = 0x02  # R  → returns action list
    ACTION_LIST_EXEC       = 0x03  # W  → param: action name string
    # 0x04 is not listed
    PLAY_STOP              = 0x05  # W
    SOUND_SWITCH           = 0x06  # W  → 0x00 mute / 0x01 unmute
    PLAY_CONTROL           = 0x07  # W  → 0x00 pause / 0x01 continue
    HEARTBEAT              = 0x08  # W  → echoed back identically
    # 0x09 is not listed
    READ_STATE             = 0x0A  # R/A → multi-field robot state
    VOLUME                 = 0x0B  # W  → 0–255
    SERVO_POWER_OFF        = 0x0C  # W  → powers off ALL servos
    SERVO_LED              = 0x0D  # W  → 0x00 off / 0x01 on
    CLOCK_CALIBRATE        = 0x0E  # W  → year/month/day/hour/min/sec
    READ_CLOCK             = 0x0F  # R
    SET_CLOCK              = 0x10  # W
    READ_SW_VERSION        = 0x11  # R  → 10-byte version info
    # 0x12–0x17 not listed
    READ_BATTERY           = 0x18  # R  → voltage(2B) + charging(1B) + pct(1B)
    LOW_VOLTAGE_ALARM      = 0x19  # A
    # 0x1A–0x1F not listed
    READ_HW_VERSION        = 0x20  # R  → version string

    # ── Servo motion ──
    SINGLE_SERVO           = 0x22  # W  → id, angle, runtime, frame_interval(2B)
    MULTI_SERVO            = 0x23  # W  → M angles + runtime + frame_interval

    # ── Servo read-back (servos powered off) ──
    READ_SINGLE_ANGLE      = 0x24  # R  → id  →  id + angle
    READ_MULTI_ANGLE       = 0x25  # R  → 0x00  →  M angle bytes

    # ── Offset ──
    SET_SINGLE_OFFSET      = 0x26  # W  → id + offset(2B signed)
    SET_MULTI_OFFSET       = 0x27  # W  → M×2B offsets
    READ_SINGLE_OFFSET     = 0x28  # R  → id  →  id + offset(2B)
    READ_MULTI_OFFSET      = 0x29  # R  → 0x00  →  M×2B offsets

    # ── Servo firmware ──
    READ_SINGLE_SERVO_VER  = 0x2A  # R  → id  →  id + version(4B)
    READ_MULTI_SERVO_VER   = 0x2B  # R  → 0x00  →  M×4B versions

    # ── Events ──
    PLAY_COMPLETE          = 0x31  # A  → action list filename
    CHARGE_DURING_PLAY     = 0x32  # W/A → 0x01 enable / 0x00 disable
    READ_SN                = 0x33  # R  → SN string
    READ_UDID              = 0x34  # R  → UDID string

    # ── Action list transfer ──
    SEND_ACTION_LIST       = 0x80  # A  → action list name string
    ACTION_LIST_DONE       = 0x81  # A  → 0x00 success / 0x01 failure


# ── Frame codec ─────────────────────────────────────────────────────

def _checksum(length: int, cmd: int, params: bytes) -> int:
    """CHECK = (length + command + sum(params)) & 0xFF"""
    total = length + cmd
    for b in params:
        total += b
    return total & 0xFF


def build_frame(cmd: int, params: bytes = b"\x00") -> bytes:
    """
    Assemble a complete wire frame.

    Per the PDF:
      Length = total bytes of (Header + Length + Command + Params + CHECK)
             = 2 + 1 + 1 + len(params) + 1
             = len(params) + 5
    """
    length = len(params) + 5
    chk = _checksum(length, cmd, params)
    return HEADER + bytes([length, cmd]) + params + bytes([chk]) + TAIL


def parse_frame(data: bytes) -> Optional[tuple[int, bytes]]:
    """
    Parse a received frame → (cmd, params) or None on failure.
    Validates header, tail, length, and checksum.
    """
    if len(data) < 6:
        return None
    if data[:2] != HEADER or data[-1:] != TAIL:
        return None

    length = data[2]
    cmd    = data[3]
    params = data[4:-2]
    chk    = data[-2]

    # Validate length field
    if length != len(params) + 5:
        return None
    # Validate checksum
    if _checksum(length, cmd, params) != chk:
        return None

    return cmd, params


def find_frames(buf: bytes) -> list[tuple[int, bytes]]:
    """
    Extract all complete frames from a byte buffer (handles streaming).
    Returns list of (cmd, params) tuples.
    """
    frames = []
    while True:
        start = buf.find(HEADER)
        if start < 0 or start + 3 >= len(buf):
            break
        length = buf[start + 2]
        # Frame spans: [start .. start+length-1] for header..CHECK, then ED at start+length
        frame_end = start + length  # index of ED byte (inclusive)
        if frame_end >= len(buf):
            break
        frame_bytes = buf[start:frame_end + 1]
        result = parse_frame(frame_bytes)
        if result:
            frames.append(result)
        buf = buf[frame_end + 1:]
    return frames


# ── Command builders ────────────────────────────────────────────────

def cmd_handshake() -> bytes:
    """0x01 — BT handshake. Response contains BT device name."""
    return build_frame(Cmd.HANDSHAKE)


def cmd_heartbeat() -> bytes:
    """0x08 — Heartbeat. Robot echoes the same frame back."""
    return build_frame(Cmd.HEARTBEAT)


def cmd_play_stop() -> bytes:
    """0x05 — Stop current playback."""
    return build_frame(Cmd.PLAY_STOP)


def cmd_sound_switch(mute: bool) -> bytes:
    """0x06 — Mute (True) or unmute (False)."""
    return build_frame(Cmd.SOUND_SWITCH, bytes([0x00 if mute else 0x01]))


def cmd_play_control(pause: bool) -> bytes:
    """0x07 — Pause (True) or continue (False)."""
    return build_frame(Cmd.PLAY_CONTROL, bytes([0x00 if pause else 0x01]))


def cmd_read_state() -> bytes:
    """0x0A — Read full robot state (sound, play, volume, servo LED, TF card)."""
    return build_frame(Cmd.READ_STATE)


def cmd_volume(level: int) -> bytes:
    """0x0B — Set volume 0–255."""
    return build_frame(Cmd.VOLUME, bytes([max(0, min(255, level))]))


def cmd_servo_power_off() -> bytes:
    """0x0C — Power off all servos (go limp). Only valid in idle state."""
    return build_frame(Cmd.SERVO_POWER_OFF)


def cmd_servo_led(on: bool) -> bytes:
    """0x0D — Control all servo indicator LEDs."""
    return build_frame(Cmd.SERVO_LED, bytes([0x01 if on else 0x00]))


def cmd_read_battery() -> bytes:
    """0x18 — Read battery: voltage(2B mV) + charging(1B) + capacity(1B 0–100)."""
    return build_frame(Cmd.READ_BATTERY)


def cmd_read_sw_version() -> bytes:
    """0x11 — Read software version (10 bytes)."""
    return build_frame(Cmd.READ_SW_VERSION)


def cmd_read_hw_version() -> bytes:
    """0x20 — Read hardware version string."""
    return build_frame(Cmd.READ_HW_VERSION)


def cmd_read_sn() -> bytes:
    """0x33 — Read robot serial number."""
    return build_frame(Cmd.READ_SN)


# ── Servo commands ──────────────────────────────────────────────────

def cmd_single_servo(
    servo_id: int,
    angle: int,
    run_time: int = 50,
    frame_interval: int = 50,
) -> bytes:
    """
    0x22 — Move a single servo.

    Per the PDF:
      Param 1 (1B): servo ID (1–16)
      Param 2 (1B): servo angle (0–180)
      Param 3 (1B): servo running time
      Param 4 (2B): receiving interval of two frames
    """
    assert 1 <= servo_id <= NUM_SERVOS, f"servo_id {servo_id} out of [1,{NUM_SERVOS}]"
    angle = max(ANGLE_MIN, min(ANGLE_MAX, angle))
    params = struct.pack(">BBBH", servo_id, angle, run_time, frame_interval)
    return build_frame(Cmd.SINGLE_SERVO, params)


def cmd_multi_servo(
    angles: list[int],
    run_time: int = 50,
    frame_interval: int = 50,
) -> bytes:
    """
    0x23 — Move all M servos simultaneously.

    Per the PDF:
      Param 1 (M bytes): angles for servo 1..M
      Param 2 (1B):      servo running time
      Param 3 (1B):      receiving interval of two frames

    Note: The PDF says frame_interval is 1B here (unlike 2B for single servo).
    The freedoom16 code packs extra bytes; we follow the spec strictly.
    """
    assert len(angles) == NUM_SERVOS, f"Expected {NUM_SERVOS} angles, got {len(angles)}"
    clamped = bytes(max(ANGLE_MIN, min(ANGLE_MAX, a)) for a in angles)
    params = clamped + struct.pack("BB", run_time, frame_interval)
    return build_frame(Cmd.MULTI_SERVO, params)


def cmd_read_single_angle(servo_id: int) -> bytes:
    """0x24 — Read back angle of one servo (must be powered off)."""
    assert 1 <= servo_id <= NUM_SERVOS
    return build_frame(Cmd.READ_SINGLE_ANGLE, bytes([servo_id]))


def cmd_read_all_angles() -> bytes:
    """0x25 — Read back angles of all M servos (must be powered off)."""
    return build_frame(Cmd.READ_MULTI_ANGLE)


def cmd_exec_action(name: str) -> bytes:
    """0x03 — Execute a named action list stored on the robot."""
    return build_frame(Cmd.ACTION_LIST_EXEC, name.encode("ascii"))


def cmd_charge_during_play(enable: bool) -> bytes:
    """0x32 — Allow/disallow charging during play."""
    return build_frame(Cmd.CHARGE_DURING_PLAY, bytes([0x01 if enable else 0x00]))


# ── Response parsers ────────────────────────────────────────────────

@dataclass
class BatteryState:
    voltage_mv: int       # millivolts
    charging: int         # 0x00=no, 0x01=yes, 0x02=no battery
    capacity_pct: int     # 0–100

    @classmethod
    def from_params(cls, params: bytes) -> "BatteryState":
        voltage = struct.unpack(">H", params[:2])[0]
        return cls(voltage_mv=voltage, charging=params[2], capacity_pct=params[3])


@dataclass
class RobotState:
    """Parsed response from 0x0A READ_STATE."""
    field_id: int
    value: int

    @classmethod
    def from_params(cls, params: bytes) -> "RobotState":
        return cls(field_id=params[0], value=params[1])


def parse_single_servo_response(params: bytes) -> tuple[int, int]:
    """Parse 0x22 response → (servo_id, status_code)."""
    return params[0], params[1]


def parse_multi_servo_response(params: bytes) -> list[int]:
    """Parse 0x23 response → list of M status codes."""
    return list(params[:NUM_SERVOS])


def parse_angle_readback(params: bytes) -> list[int]:
    """Parse 0x25 response → list of M angles (0xFF = no reply, 0xFE = bad ID)."""
    return list(params[:NUM_SERVOS])


# ── Home / neutral pose ─────────────────────────────────────────────

# Approximate factory-default standing pose (all servos at mechanical midpoint)
HOME_POSE: list[int] = [
    # Source: Alpha1s_2.xml InitAngle values (UBTECH's 3D model config)
    90,   # 1  R shoulder    axis=(+1,0,0)
    90,   # 2  R upper arm   axis=(0,+1,0)
    90,   # 3  R forearm     axis=(0,+1,0)
    90,   # 4  L shoulder    axis=(-1,0,0)
    90,   # 5  L upper arm   axis=(0,+1,0)
    90,   # 6  L forearm     axis=(0,+1,0)
    90,   # 7  R hip yaw     axis=(0,-1,0)
    60,   # 8  R hip roll    axis=(+1,0,0)   ← factory offset
    76,   # 9  R hip pitch   axis=(-1,0,0)   ← factory offset
    110,  # 10 R knee        axis=(-1,0,0)   ← factory offset
    90,   # 11 R ankle       axis=(0,-1,0)
    90,   # 12 L hip yaw     axis=(0,-1,0)
    120,  # 13 L hip roll    axis=(-1,0,0)   ← factory offset
    104,  # 14 L hip pitch   axis=(+1,0,0)   ← factory offset
    70,   # 15 L knee        axis=(+1,0,0)   ← factory offset
    90,   # 16 L ankle       axis=(0,-1,0)
]

# Named servo indices (0-indexed for Python, add 1 for wire servo_id)
class ServoIndex:
    """
    Zero-indexed servo positions within the 16-element angle array.

    CORRECTED mapping from Alpha1s_2.xml (UBTECH's own 3D model config):
      1-3:   Right arm   (shoulder, upper arm, forearm)
      4-6:   Left arm    (shoulder, upper arm, forearm)
      7-11:  Right leg   (hip yaw, hip roll, hip pitch, knee, ankle)
      12-16: Left leg    (hip yaw, hip roll, hip pitch, knee, ankle)

    NOTE: Community projects (freedoom16, alpha-hacks) assumed 4-8=R leg,
    9-13=L leg, 14-16=L arm. This was WRONG. The XML with Chinese comments
    (右手=right hand, 左手=left hand) is authoritative.
    """
    # Right arm (servo IDs 1-3)
    R_SHOULDER  = 0   # servo ID 1,  axis=(+1,0,0)
    R_UPPER_ARM = 1   # servo ID 2,  axis=(0,+1,0)
    R_FOREARM   = 2   # servo ID 3,  axis=(0,+1,0)
    # Left arm (servo IDs 4-6)
    L_SHOULDER  = 3   # servo ID 4,  axis=(-1,0,0)
    L_UPPER_ARM = 4   # servo ID 5,  axis=(0,+1,0)
    L_FOREARM   = 5   # servo ID 6,  axis=(0,+1,0)
    # Right leg (servo IDs 7-11)
    R_HIP_YAW   = 6   # servo ID 7,  axis=(0,-1,0)
    R_HIP_ROLL  = 7   # servo ID 8,  axis=(+1,0,0)
    R_HIP_PITCH = 8   # servo ID 9,  axis=(-1,0,0)
    R_KNEE       = 9   # servo ID 10, axis=(-1,0,0)
    R_ANKLE      = 10  # servo ID 11, axis=(0,-1,0)
    # Left leg (servo IDs 12-16)
    L_HIP_YAW   = 11  # servo ID 12, axis=(0,-1,0)
    L_HIP_ROLL  = 12  # servo ID 13, axis=(-1,0,0)
    L_HIP_PITCH = 13  # servo ID 14, axis=(+1,0,0)
    L_KNEE       = 14  # servo ID 15, axis=(+1,0,0)
    L_ANKLE      = 15  # servo ID 16, axis=(0,-1,0)

    # Group masks for convenience
    RIGHT_ARM = [0, 1, 2]
    LEFT_ARM  = [3, 4, 5]
    RIGHT_LEG = [6, 7, 8, 9, 10]
    LEFT_LEG  = [11, 12, 13, 14, 15]
    ARMS = RIGHT_ARM + LEFT_ARM
    LEGS = RIGHT_LEG + LEFT_LEG
