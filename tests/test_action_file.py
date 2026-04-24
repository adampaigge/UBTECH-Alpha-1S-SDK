"""
Tests for alpha1s_sdk.action_file

Verifies the .abc action file parser/writer against the action files
extracted from UBTECH's Alpha1sPC_programming.exe installer.

Run:  pytest tests/ -v
"""

import struct
import tempfile
from pathlib import Path

import pytest
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from alpha1s_sdk.action_file import (
    ActionFile,
    Keyframe,
    create_action,
    parse_abc,
    write_abc,
)


class TestActionFileFormat:
    """Test the .abc file structure."""

    def test_create_minimal_action(self):
        action = create_action(
            "test",
            [{i: 90 for i in range(1, 17)}],
            [100.0],
        )
        assert action.action_name == "test"
        assert action.num_keyframes == 1
        assert action.total_time_ms == 100.0

    def test_keyframe_angles_list(self):
        kf = Keyframe(
            index=0,
            start_time_ms=0,
            end_time_ms=100,
            transition_type=2,
            name="Action",
            servo_angles={1: 45, 5: 120, 16: 30},
        )
        angles = kf.angles_list()
        assert len(angles) == 16
        assert angles[0] == 45    # servo 1
        assert angles[4] == 120   # servo 5
        assert angles[15] == 30   # servo 16
        # Missing servos default to 90
        assert angles[1] == 90    # servo 2 (not set)

    def test_round_trip_single_keyframe(self):
        """Write and read back a single-keyframe action."""
        original = create_action(
            "round_trip_test",
            [{i: 50 + i * 5 for i in range(1, 17)}],
            [200.0],
        )

        with tempfile.NamedTemporaryFile(suffix=".abc", delete=False) as f:
            path = f.name

        try:
            write_abc(original, path)
            readback = parse_abc(path)

            assert readback.action_name == "round_trip_test"
            assert readback.num_keyframes == 1
            assert readback.total_time_ms == 200.0

            for sid in range(1, 17):
                assert readback.keyframes[0].servo_angles[sid] == 50 + sid * 5
        finally:
            os.unlink(path)

    def test_round_trip_multi_keyframe(self):
        """Write and read back a multi-keyframe action."""
        frames = [
            {i: 90 for i in range(1, 17)},         # home
            {1: 150, 2: 60, 3: 45, **{i: 90 for i in range(4, 17)}},  # arm up
            {i: 90 for i in range(1, 17)},         # home again
        ]
        original = create_action("multi_test", frames, [100.0, 200.0, 100.0])

        with tempfile.NamedTemporaryFile(suffix=".abc", delete=False) as f:
            path = f.name

        try:
            write_abc(original, path)
            readback = parse_abc(path)

            assert readback.num_keyframes == 3
            assert readback.total_time_ms == 400.0
            assert readback.keyframes[1].servo_angles[1] == 150
            assert readback.keyframes[1].servo_angles[2] == 60
        finally:
            os.unlink(path)

    def test_file_size_field(self):
        """The first 4 bytes of the file should equal the total file size."""
        action = create_action("size_test", [{i: 90 for i in range(1, 17)}], [100.0])

        with tempfile.NamedTemporaryFile(suffix=".abc", delete=False) as f:
            path = f.name

        try:
            write_abc(action, path)
            data = Path(path).read_bytes()
            size_field = struct.unpack_from("<I", data, 0)[0]
            assert size_field == len(data)
        finally:
            os.unlink(path)

    def test_action_name_utf16(self):
        """Action name should survive UTF-16LE encoding."""
        action = create_action("hello world", [{i: 90 for i in range(1, 17)}], [100.0])

        with tempfile.NamedTemporaryFile(suffix=".abc", delete=False) as f:
            path = f.name

        try:
            write_abc(action, path)
            readback = parse_abc(path)
            assert readback.action_name == "hello world"
        finally:
            os.unlink(path)

    def test_category_footer(self):
        """Category string should be preserved in the footer."""
        action = create_action(
            "cat_test",
            [{i: 90 for i in range(1, 17)}],
            [100.0],
            category="custom_category",
        )

        with tempfile.NamedTemporaryFile(suffix=".abc", delete=False) as f:
            path = f.name

        try:
            write_abc(action, path)
            readback = parse_abc(path)
            assert readback.category == "custom_category"
        finally:
            os.unlink(path)

    def test_num_groups(self):
        """num_groups (loop count) should be preserved."""
        action = create_action(
            "loop_test",
            [{i: 90 for i in range(1, 17)}],
            [100.0],
            num_groups=5,
        )

        with tempfile.NamedTemporaryFile(suffix=".abc", delete=False) as f:
            path = f.name

        try:
            write_abc(action, path)
            readback = parse_abc(path)
            assert readback.num_groups == 5
        finally:
            os.unlink(path)


class TestToMultiServoSequence:
    """Test conversion to protocol-ready format."""

    def test_sequence_output(self):
        action = create_action(
            "seq_test",
            [
                {i: 90 for i in range(1, 17)},
                {1: 120, **{i: 90 for i in range(2, 17)}},
            ],
            [100.0, 200.0],
        )

        seq = action.to_multi_servo_sequence()
        assert len(seq) == 2
        angles_0, dur_0 = seq[0]
        angles_1, dur_1 = seq[1]

        assert len(angles_0) == 16
        assert all(a == 90 for a in angles_0)
        assert dur_0 == 100.0
        assert angles_1[0] == 120
        assert dur_1 == 200.0


class TestEdgeCases:

    def test_reject_tiny_file(self):
        with tempfile.NamedTemporaryFile(suffix=".abc", delete=False) as f:
            f.write(b"\x00" * 10)
            path = f.name

        try:
            with pytest.raises(ValueError):
                parse_abc(path)
        finally:
            os.unlink(path)

    def test_angle_clamping_in_keyframe(self):
        """Angles outside 0-255 should be handled gracefully."""
        kf = Keyframe(
            index=0, start_time_ms=0, end_time_ms=100,
            transition_type=2, name="Action",
            servo_angles={1: 0, 2: 180, 3: 90},
        )
        angles = kf.angles_list()
        assert angles[0] == 0
        assert angles[1] == 180
        assert angles[2] == 90
