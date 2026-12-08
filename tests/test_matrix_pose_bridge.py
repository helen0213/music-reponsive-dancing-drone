"""Duckiematrix true-pose bridge: CBOR decoding and engine -> ENU conversion.

The ROS node itself (HTTP polling, publishing) is only exercised in the sim.
"""

import math
import struct

import pytest

from drone_primitives.matrix_pose_bridge import _cbor_item, engine_pose_to_enu, yaw_from_quaternion


def _cbor_str(s):
    b = s.encode()
    return bytes([0x60 | len(b)]) + b


def _cbor_map(d):
    out = bytes([0xA0 | len(d)])
    for k, v in d.items():
        out += _cbor_str(k)
        if isinstance(v, dict):
            out += _cbor_map(v)
        elif isinstance(v, float):
            out += b"\xfb" + struct.pack(">d", v)
        else:
            out += bytes([v])  # small non-negative int
    return out


def _pose(x, y, z, yaw):
    return {"position": {"x": x, "y": y, "z": z},
            "rotation": {"w": math.cos(yaw / 2), "x": 0.0, "y": 0.0, "z": math.sin(yaw / 2)}}


def test_fallback_decoder_reads_a_pose_message():
    msg = _pose(1.25, -0.5, 0.7, 0.3)
    decoded, end = _cbor_item(_cbor_map(msg), 0)
    assert decoded == msg
    assert end == len(_cbor_map(msg))


def test_fallback_decoder_scalars():
    assert _cbor_item(b"\x18\x2a", 0)[0] == 42
    assert _cbor_item(b"\x20", 0)[0] == -1
    assert _cbor_item(b"\xf5", 0)[0] is True
    assert _cbor_item(b"\xf9\x3c\x00", 0)[0] == 1.0  # half float
    assert _cbor_item(b"\xfa" + struct.pack(">f", 0.5), 0)[0] == 0.5
    assert _cbor_item(b"\x82\x01\x02", 0)[0] == [1, 2]
    assert _cbor_item(b"\xc1\x01", 0)[0] == 1  # tagged value kept


def test_yaw_from_quaternion():
    for yaw in (0.0, 0.5, -1.2, 3.0):
        assert yaw_from_quaternion(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)) == pytest.approx(yaw)


def test_identity_conversion():
    assert engine_pose_to_enu(_pose(1.0, 2.0, 0.7, 0.4)) == pytest.approx((1.0, 2.0, 0.7, 0.4))


def test_mirror_y_flips_y_and_yaw():
    assert engine_pose_to_enu(_pose(1.0, 2.0, 0.7, 0.4), mirror_y=True) == pytest.approx((1.0, -2.0, 0.7, -0.4))


def test_yaw_offset_rotates_about_z():
    x, y, z, yaw = engine_pose_to_enu(_pose(1.0, 0.0, 0.7, 0.0), yaw_offset=math.pi / 2)
    assert (x, y, z, yaw) == pytest.approx((0.0, 1.0, 0.7, math.pi / 2))
