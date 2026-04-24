"""
Alpha 1S .abc action file parser.
=================================
Reverse-engineered from action files bundled with Alpha1sPC_programming.exe
(UBTECH's PC programming software, built with Delphi/Borland, distributed as
an Inno Setup installer).

File format (.abc / .aesx are the same structure):

FILE HEADER (64 bytes)
  [0:4]    u32_le   file_size       — total file size in bytes
  [4:8]    u32_le   num_groups      — number of top-level action groups (loop count)
  [8:12]   u32_le   reserved        — always 0
  [12:16]  f32_le   total_time_ms   — total duration in milliseconds
  [16:64]  wchar[24] action_name    — UTF-16LE, null-padded to 48 bytes

After the header, 12 bytes of padding (3× u32 = 0), then:
  [76:80]  u32_le   num_keyframes   — number of keyframes

KEYFRAME (repeated num_keyframes times):
  [+0 :+4 ]  u32_le   keyframe_size_1  — size of this keyframe block (typ. 212=0xD4)
  [+4 :+8 ]  u32_le   keyframe_size_2  — same value repeated
  [+8 :+12]  u32_le   transition_type  — interpolation mode? (2 = linear?)
  [+12:+16]  f32_le   start_time_ms    — start time for this keyframe
  [+16:+20]  f32_le   end_time_ms      — end time / duration
  [+20:+68]  wchar[24] keyframe_name   — typically "Action", UTF-16LE, null-padded
  [+68:+88]  20 bytes  padding          — zeros
  [+88:+92]  u32_le   servo_block_mark1 — servo data block size (typ. 132=0x84)
  [+92:+96]  u32_le   servo_block_mark2 — same value repeated
  [+96:+224] 16× (u32_le servo_id, u32_le angle)  — 128 bytes of servo data

  Total keyframe size: 224 bytes

FILE FOOTER:
  u32_le   category_name_length
  ascii    category_name          — e.g. "motion"

The servo data uses 1-indexed IDs (1–16) matching the BT protocol servo numbering.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class Keyframe:
    """A single pose keyframe within an action."""
    index: int
    start_time_ms: float
    end_time_ms: float
    transition_type: int        # 2 = linear interpolation (observed)
    name: str                   # typically "Action"
    servo_angles: dict[int, int]  # servo_id (1-16) → angle (0-180)

    @property
    def duration_ms(self) -> float:
        return self.end_time_ms - self.start_time_ms

    def angles_list(self) -> list[int]:
        """Return angles as a 16-element list ordered by servo ID 1–16."""
        return [self.servo_angles.get(i, 90) for i in range(1, 17)]


@dataclass
class ActionFile:
    """Parsed .abc action file."""
    filename: str
    file_size: int
    num_groups: int             # top-level repeat count
    total_time_ms: float
    action_name: str
    keyframes: list[Keyframe]
    category: str = "motion"    # footer category string

    @property
    def num_keyframes(self) -> int:
        return len(self.keyframes)

    def to_multi_servo_sequence(self) -> list[tuple[list[int], float]]:
        """
        Convert to a sequence of (angles_list, duration_ms) tuples
        suitable for feeding to cmd_multi_servo.
        """
        seq = []
        for kf in self.keyframes:
            seq.append((kf.angles_list(), kf.end_time_ms - kf.start_time_ms))
        return seq


# ── Constants ───────────────────────────────────────────────────────

_HEADER_SIZE = 64       # file header
_PADDING_AFTER_HEADER = 12  # 3× u32 zeros
_KEYFRAME_SIZE = 224    # each keyframe block
_NAME_FIELD_SIZE = 48   # UTF-16LE name field (24 wchars)


# ── Parser ──────────────────────────────────────────────────────────

def parse_abc(filepath: str | Path) -> ActionFile:
    """
    Parse an Alpha 1S .abc action file.

    Args:
        filepath: Path to the .abc file.

    Returns:
        ActionFile with all keyframes and servo angles.

    Raises:
        ValueError: If the file format doesn't match expected structure.
    """
    filepath = Path(filepath)
    data = filepath.read_bytes()

    if len(data) < _HEADER_SIZE + _PADDING_AFTER_HEADER + 4:
        raise ValueError(f"File too small: {len(data)} bytes")

    # ── File header ──
    file_size = struct.unpack_from("<I", data, 0)[0]
    num_groups = struct.unpack_from("<I", data, 4)[0]
    total_time_ms = struct.unpack_from("<f", data, 12)[0]
    action_name = data[16:64].decode("utf-16-le", errors="replace").rstrip("\x00")

    # ── Skip padding, read keyframe count ──
    offset = _HEADER_SIZE + _PADDING_AFTER_HEADER
    num_keyframes = struct.unpack_from("<I", data, offset)[0]
    offset += 4

    # ── Parse keyframes ──
    keyframes: list[Keyframe] = []

    for kf_idx in range(num_keyframes):
        if offset + _KEYFRAME_SIZE > len(data):
            break

        # Keyframe header
        kf_size_1 = struct.unpack_from("<I", data, offset)[0]
        kf_size_2 = struct.unpack_from("<I", data, offset + 4)[0]
        transition = struct.unpack_from("<I", data, offset + 8)[0]
        start_ms = struct.unpack_from("<f", data, offset + 12)[0]
        end_ms = struct.unpack_from("<f", data, offset + 16)[0]
        kf_name = data[offset + 20:offset + 20 + _NAME_FIELD_SIZE].decode(
            "utf-16-le", errors="replace"
        ).rstrip("\x00")

        # Skip to servo data (offset +88 from keyframe start)
        servo_offset = offset + 88 + 8  # +8 for the two servo block markers

        servo_angles: dict[int, int] = {}
        for s in range(16):
            sid = struct.unpack_from("<I", data, servo_offset)[0]
            ang = struct.unpack_from("<I", data, servo_offset + 4)[0]
            servo_offset += 8
            if 1 <= sid <= 16 and 0 <= ang <= 255:
                servo_angles[sid] = ang

        keyframes.append(Keyframe(
            index=kf_idx,
            start_time_ms=start_ms,
            end_time_ms=end_ms,
            transition_type=transition,
            name=kf_name,
            servo_angles=servo_angles,
        ))

        offset += _KEYFRAME_SIZE

    # ── Footer: category name ──
    category = "motion"
    if offset + 4 < len(data):
        cat_len = struct.unpack_from("<I", data, offset)[0]
        offset += 4
        if 0 < cat_len < 100 and offset + cat_len <= len(data):
            category = data[offset:offset + cat_len].decode("ascii", errors="replace")

    return ActionFile(
        filename=filepath.name,
        file_size=file_size,
        num_groups=num_groups,
        total_time_ms=total_time_ms,
        action_name=action_name,
        keyframes=keyframes,
        category=category,
    )


def write_abc(action: ActionFile, filepath: str | Path) -> None:
    """
    Write an ActionFile back to .abc format.
    Enables creating custom action files programmatically.
    """
    filepath = Path(filepath)
    buf = bytearray()

    # ── File header ──
    num_keyframes = len(action.keyframes)
    # Name as UTF-16LE, padded to 48 bytes
    name_encoded = action.action_name.encode("utf-16-le")[:46]
    name_padded = name_encoded.ljust(_NAME_FIELD_SIZE, b"\x00")

    # Placeholder for file_size (we'll patch it at the end)
    buf += struct.pack("<I", 0)  # file_size placeholder
    buf += struct.pack("<I", action.num_groups)
    buf += struct.pack("<I", 0)  # reserved
    buf += struct.pack("<f", action.total_time_ms)
    buf += name_padded

    # ── Padding + keyframe count ──
    buf += b"\x00" * _PADDING_AFTER_HEADER
    buf += struct.pack("<I", num_keyframes)

    # ── Keyframes ──
    for kf in action.keyframes:
        kf_buf = bytearray()

        # Header
        kf_buf += struct.pack("<I", 212)  # keyframe_size_1
        kf_buf += struct.pack("<I", 212)  # keyframe_size_2
        kf_buf += struct.pack("<I", kf.transition_type)
        kf_buf += struct.pack("<f", kf.start_time_ms)
        kf_buf += struct.pack("<f", kf.end_time_ms)

        # Keyframe name
        kf_name_enc = kf.name.encode("utf-16-le")[:46]
        kf_buf += kf_name_enc.ljust(_NAME_FIELD_SIZE, b"\x00")

        # Padding (20 bytes)
        kf_buf += b"\x00" * 20

        # Servo block markers
        kf_buf += struct.pack("<I", 132)  # servo_block_mark1
        kf_buf += struct.pack("<I", 132)  # servo_block_mark2

        # Servo data: 16 × (id, angle)
        for sid in range(1, 17):
            angle = kf.servo_angles.get(sid, 90)
            kf_buf += struct.pack("<II", sid, angle)

        assert len(kf_buf) == _KEYFRAME_SIZE
        buf += kf_buf

    # ── Footer ──
    cat = action.category.encode("ascii")
    buf += struct.pack("<I", len(cat))
    buf += cat

    # Patch file_size
    struct.pack_into("<I", buf, 0, len(buf))

    filepath.write_bytes(bytes(buf))


# ── Convenience ─────────────────────────────────────────────────────

def create_action(
    name: str,
    keyframes: list[dict[int, int]],
    durations_ms: list[float] | None = None,
    num_groups: int = 1,
    category: str = "motion",
) -> ActionFile:
    """
    Create an ActionFile programmatically.

    Args:
        name: Action name (e.g. "wave_hello")
        keyframes: List of {servo_id: angle} dicts, one per keyframe
        durations_ms: Duration for each keyframe transition. Defaults to 200ms each.
        num_groups: How many times to repeat the full sequence
        category: Category string for the footer
    """
    if durations_ms is None:
        durations_ms = [200.0] * len(keyframes)

    total = sum(durations_ms)
    kf_list = []
    t = 0.0
    for i, (angles, dur) in enumerate(zip(keyframes, durations_ms)):
        kf_list.append(Keyframe(
            index=i,
            start_time_ms=t,
            end_time_ms=t + dur,
            transition_type=2,
            name="Action",
            servo_angles=angles,
        ))
        t += dur

    return ActionFile(
        filename=f"{name}.abc",
        file_size=0,  # will be computed on write
        num_groups=num_groups,
        total_time_ms=total,
        action_name=name,
        keyframes=kf_list,
        category=category,
    )
