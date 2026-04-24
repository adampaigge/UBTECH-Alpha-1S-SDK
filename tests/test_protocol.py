"""
Tests for alpha1s_sdk.protocol

Run:  pytest tests/ -v
"""

import struct
import pytest
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from alpha1s_sdk.protocol import (
    HEADER, TAIL, NUM_SERVOS, ANGLE_MIN, ANGLE_MAX,
    Cmd, ServoIndex, HOME_POSE,
    build_frame, parse_frame, find_frames, _checksum,
    cmd_handshake, cmd_heartbeat, cmd_play_stop,
    cmd_sound_switch, cmd_play_control, cmd_read_state,
    cmd_volume, cmd_servo_power_off, cmd_servo_led,
    cmd_read_battery, cmd_read_sw_version, cmd_read_hw_version, cmd_read_sn,
    cmd_single_servo, cmd_multi_servo,
    cmd_read_single_angle, cmd_read_all_angles,
    cmd_exec_action, cmd_charge_during_play,
    BatteryState, parse_single_servo_response, parse_multi_servo_response,
    parse_angle_readback,
)


# ── Frame structure tests ───────────────────────────────────────────

class TestFrameCodec:
    """Verify wire format matches the V20151215 spec."""

    def test_header_and_tail(self):
        frame = build_frame(0x01)
        assert frame[:2] == b"\xfb\xbf", "Header must be FB BF"
        assert frame[-1:] == b"\xed", "Tail must be ED"

    def test_length_field(self):
        """Length = total bytes of (Header + Length + Cmd + Params + CHECK)"""
        # Single param byte 0x00
        frame = build_frame(0x01)  # default param = b"\x00"
        length = frame[2]
        # Header(2) + Length(1) + Cmd(1) + Params(1) + CHECK(1) = 6
        assert length == 6

    def test_length_multi_param(self):
        frame = build_frame(0x23, b"\x5a" * 18)
        length = frame[2]
        assert length == 18 + 5  # params + 5

    def test_checksum(self):
        """CHECK = (Length + Cmd + sum(Params)) & 0xFF"""
        params = b"\x01\x5a\x32\x00\x32"
        cmd = 0x22
        length = len(params) + 5
        expected = (length + cmd + sum(params)) & 0xFF
        assert _checksum(length, cmd, params) == expected

    def test_roundtrip(self):
        """build_frame → parse_frame should recover cmd and params."""
        for cmd_val in [0x01, 0x08, 0x22, 0x23, 0x25]:
            params = bytes(range(1, 10))
            frame = build_frame(cmd_val, params)
            result = parse_frame(frame)
            assert result is not None, f"Failed to parse cmd 0x{cmd_val:02X}"
            assert result[0] == cmd_val
            assert result[1] == params

    def test_parse_rejects_bad_header(self):
        frame = build_frame(0x01)
        corrupted = b"\x00\x00" + frame[2:]
        assert parse_frame(corrupted) is None

    def test_parse_rejects_bad_tail(self):
        frame = build_frame(0x01)
        corrupted = frame[:-1] + b"\x00"
        assert parse_frame(corrupted) is None

    def test_parse_rejects_bad_checksum(self):
        frame = bytearray(build_frame(0x01))
        frame[-2] ^= 0xFF  # flip checksum
        assert parse_frame(bytes(frame)) is None

    def test_parse_rejects_bad_length(self):
        frame = bytearray(build_frame(0x01))
        frame[2] = 99  # wrong length
        assert parse_frame(bytes(frame)) is None

    def test_parse_rejects_short_data(self):
        assert parse_frame(b"\xfb\xbf\x06") is None
        assert parse_frame(b"") is None
        assert parse_frame(b"\x00") is None


# ── Stream parser tests ─────────────────────────────────────────────

class TestFindFrames:

    def test_single_frame(self):
        frame = cmd_heartbeat()
        found = find_frames(frame)
        assert len(found) == 1
        assert found[0][0] == Cmd.HEARTBEAT

    def test_multiple_frames(self):
        stream = cmd_heartbeat() + cmd_handshake() + cmd_read_battery()
        found = find_frames(stream)
        assert len(found) == 3
        assert found[0][0] == Cmd.HEARTBEAT
        assert found[1][0] == Cmd.HANDSHAKE
        assert found[2][0] == Cmd.READ_BATTERY

    def test_garbage_between_frames(self):
        stream = b"\x00\x00\x00" + cmd_heartbeat() + b"\xff\xff" + cmd_handshake()
        found = find_frames(stream)
        assert len(found) == 2

    def test_truncated_frame(self):
        frame = cmd_heartbeat()
        truncated = frame[:4]  # cut short
        found = find_frames(truncated)
        assert len(found) == 0

    def test_empty_buffer(self):
        assert find_frames(b"") == []

    def test_all_command_types(self):
        """Build one of every command, concatenate, parse them all back."""
        frames = [
            cmd_heartbeat(),
            cmd_handshake(),
            cmd_play_stop(),
            cmd_read_battery(),
            cmd_read_sw_version(),
            cmd_read_hw_version(),
            cmd_servo_power_off(),
            cmd_read_all_angles(),
            cmd_single_servo(1, 90),
            cmd_multi_servo([90] * 16),
        ]
        stream = b"".join(frames)
        found = find_frames(stream)
        assert len(found) == len(frames)


# ── Command builder tests ───────────────────────────────────────────

class TestCommandBuilders:

    def test_handshake(self):
        frame = cmd_handshake()
        cmd, params = parse_frame(frame)
        assert cmd == Cmd.HANDSHAKE
        assert params == b"\x00"

    def test_heartbeat(self):
        cmd, params = parse_frame(cmd_heartbeat())
        assert cmd == Cmd.HEARTBEAT

    def test_sound_switch_mute(self):
        cmd, params = parse_frame(cmd_sound_switch(mute=True))
        assert cmd == Cmd.SOUND_SWITCH
        assert params == b"\x00"

    def test_sound_switch_unmute(self):
        cmd, params = parse_frame(cmd_sound_switch(mute=False))
        assert cmd == Cmd.SOUND_SWITCH
        assert params == b"\x01"

    def test_play_control_pause(self):
        cmd, params = parse_frame(cmd_play_control(pause=True))
        assert cmd == Cmd.PLAY_CONTROL
        assert params == b"\x00"

    def test_volume_clamp(self):
        cmd, params = parse_frame(cmd_volume(300))
        assert params == b"\xff"

        cmd, params = parse_frame(cmd_volume(-10))
        assert params == b"\x00"

    def test_servo_led_on(self):
        cmd, params = parse_frame(cmd_servo_led(on=True))
        assert cmd == Cmd.SERVO_LED
        assert params == b"\x01"

    def test_exec_action(self):
        cmd, params = parse_frame(cmd_exec_action("walk_forward"))
        assert cmd == Cmd.ACTION_LIST_EXEC
        assert params == b"walk_forward"

    def test_charge_during_play(self):
        cmd, params = parse_frame(cmd_charge_during_play(enable=True))
        assert cmd == Cmd.CHARGE_DURING_PLAY
        assert params == b"\x01"


# ── Servo command tests ─────────────────────────────────────────────

class TestServoCommands:

    def test_single_servo_params(self):
        """
        Per PDF: Param1=ID(1B), Param2=angle(1B),
                 Param3=runtime(1B), Param4=frame_interval(2B)
        """
        cmd, params = parse_frame(cmd_single_servo(5, 120, 50, 100))
        assert cmd == Cmd.SINGLE_SERVO
        assert params[0] == 5    # servo ID
        assert params[1] == 120  # angle
        assert params[2] == 50   # run_time
        # frame_interval is big-endian 2 bytes
        interval = struct.unpack(">H", params[3:5])[0]
        assert interval == 100

    def test_single_servo_id_range(self):
        with pytest.raises(AssertionError):
            cmd_single_servo(0, 90)
        with pytest.raises(AssertionError):
            cmd_single_servo(17, 90)

    def test_single_servo_angle_clamp(self):
        cmd, params = parse_frame(cmd_single_servo(1, 200))
        assert params[1] == 180  # clamped to max

        cmd, params = parse_frame(cmd_single_servo(1, -10))
        assert params[1] == 0    # clamped to min

    def test_multi_servo_params(self):
        """
        Per PDF: Param1=M angle bytes, Param2=runtime(1B), Param3=interval(1B)
        """
        angles = list(range(10, 170, 10))[:16]  # 16 values
        cmd, params = parse_frame(cmd_multi_servo(angles, run_time=30, frame_interval=40))
        assert cmd == Cmd.MULTI_SERVO
        # First 16 bytes are angles
        for i in range(16):
            assert params[i] == angles[i]
        # Then runtime + interval
        assert params[16] == 30
        assert params[17] == 40

    def test_multi_servo_wrong_count(self):
        with pytest.raises(AssertionError):
            cmd_multi_servo([90] * 15)
        with pytest.raises(AssertionError):
            cmd_multi_servo([90] * 17)

    def test_multi_servo_angle_clamping(self):
        angles = [-10, 200] + [90] * 14
        cmd, params = parse_frame(cmd_multi_servo(angles))
        assert params[0] == 0    # clamped
        assert params[1] == 180  # clamped

    def test_read_single_angle(self):
        cmd, params = parse_frame(cmd_read_single_angle(7))
        assert cmd == Cmd.READ_SINGLE_ANGLE
        assert params == bytes([7])

    def test_read_all_angles(self):
        cmd, params = parse_frame(cmd_read_all_angles())
        assert cmd == Cmd.READ_MULTI_ANGLE


# ── Response parser tests ───────────────────────────────────────────

class TestResponseParsers:

    def test_battery_state(self):
        # Simulate: 7400mV, charging, 85%
        params = struct.pack(">H", 7400) + bytes([0x01, 85])
        bat = BatteryState.from_params(params)
        assert bat.voltage_mv == 7400
        assert bat.charging == 1
        assert bat.capacity_pct == 85

    def test_single_servo_response(self):
        params = bytes([5, 0x00])  # servo 5, success
        sid, status = parse_single_servo_response(params)
        assert sid == 5
        assert status == 0x00

    def test_multi_servo_response(self):
        params = bytes([0x00] * 16)  # all success
        result = parse_multi_servo_response(params)
        assert len(result) == 16
        assert all(r == 0 for r in result)

    def test_angle_readback(self):
        # Simulate: 14 good angles + 1 no-reply + 1 bad-id
        params = bytes(range(80, 94)) + bytes([0xFF, 0xFE])
        result = parse_angle_readback(params)
        assert len(result) == 16
        assert result[14] == 0xFF  # no reply
        assert result[15] == 0xFE  # bad ID


# ── Servo index / home pose tests ──────────────────────────────────

class TestServoMapping:

    def test_home_pose_length(self):
        assert len(HOME_POSE) == NUM_SERVOS

    def test_home_pose_values(self):
        # Factory default is NOT all-90 (extracted from UBTECH PC software)
        assert HOME_POSE[0] == 90   # R shoulder
        assert HOME_POSE[7] == 60   # R ankle (factory offset)
        assert HOME_POSE[8] == 76   # L hip yaw (factory offset)
        assert HOME_POSE[9] == 110  # L hip roll (factory offset)
        assert HOME_POSE[12] == 120 # L ankle (factory offset)
        assert HOME_POSE[14] == 70  # L upper arm (factory offset)

    def test_servo_index_groups(self):
        assert len(ServoIndex.RIGHT_ARM) == 3   # servos 1-3
        assert len(ServoIndex.LEFT_ARM) == 3   # servos 4-6
        assert len(ServoIndex.RIGHT_LEG) == 5  # servos 7-11
        assert len(ServoIndex.LEFT_LEG) == 5   # servos 12-16
        assert len(ServoIndex.ARMS) == 6
        assert len(ServoIndex.LEGS) == 10
        # All 16 covered
        all_indices = set(ServoIndex.ARMS + ServoIndex.LEGS)
        assert all_indices == set(range(16))

    def test_servo_index_no_overlap(self):
        arms = set(ServoIndex.ARMS)
        legs = set(ServoIndex.LEGS)
        assert arms.isdisjoint(legs)


# ── Cmd enum completeness ──────────────────────────────────────────

class TestCmdEnum:
    """Verify all commands from the PDF are represented."""

    EXPECTED_CMDS = {
        0x01, 0x02, 0x03, 0x05, 0x06, 0x07, 0x08, 0x0A, 0x0B, 0x0C, 0x0D,
        0x0E, 0x0F, 0x10, 0x11, 0x18, 0x19, 0x20,
        0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B,
        0x31, 0x32, 0x33, 0x34, 0x80, 0x81,
    }

    def test_all_pdf_commands_exist(self):
        enum_values = {c.value for c in Cmd}
        missing = self.EXPECTED_CMDS - enum_values
        assert not missing, f"Missing command(s) from PDF: {[hex(x) for x in missing]}"

    def test_no_extra_commands(self):
        """No invented commands that aren't in the spec."""
        enum_values = {c.value for c in Cmd}
        extra = enum_values - self.EXPECTED_CMDS
        assert not extra, f"Extra command(s) not in PDF: {[hex(x) for x in extra]}"
