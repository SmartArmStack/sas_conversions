# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_conversions.
#
#    sas_conversions is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_conversions is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_conversions.  If not, see <https://www.gnu.org/licenses/>.
"""Tests for the Python conversions. The C++ ones are separate code, see test_conversions.cpp."""

from math import cos, sin

import numpy as np
import pytest
import rclpy
from dqrobotics import E_, i_, j_, k_, vec8
from geometry_msgs.msg import Point, Pose, Quaternion, Twist, Vector3, Wrench
from rclpy.time import Time
from rclpy.utilities import try_shutdown

import sas_conversions as sc

VECTOR = 1 * i_ - 2 * j_ + 3 * k_
OTHER_VECTOR = 4 * i_ + 5 * j_ - 6 * k_
ROTATION = cos(0.3) + sin(0.3) * (0.6 * i_ - 0.8 * k_)
POSE = ROTATION + 0.5 * E_ * VECTOR * ROTATION

POINT_MSG = Point(x=1.0, y=-2.0, z=3.0)
QUATERNION_MSG = Quaternion(w=cos(0.3), x=0.6 * sin(0.3), y=0.0, z=-0.8 * sin(0.3))
VECTOR_MSG = Vector3(x=1.0, y=-2.0, z=3.0)
OTHER_VECTOR_MSG = Vector3(x=4.0, y=5.0, z=-6.0)


def assert_dq(actual, expected):
    np.testing.assert_allclose(vec8(actual), vec8(expected), atol=1e-12)


def assert_msg(actual, expected):
    """Compare the numbers in two messages of the same type, whatever their nesting."""
    assert type(actual) is type(expected)
    for field in expected.get_fields_and_field_types():
        value = getattr(expected, field)
        if isinstance(value, float):
            assert getattr(actual, field) == pytest.approx(value, abs=1e-12), field
        else:
            assert_msg(getattr(actual, field), value)


@pytest.fixture(scope="module")
def node():
    rclpy.init()
    node = rclpy.create_node("test_conversions")
    yield node
    node.destroy_node()
    try_shutdown()


@pytest.mark.parametrize("to_msg, to_dq, dq, msg", [
    (sc.dq_to_geometry_msgs_point, sc.geometry_msgs_point_to_dq, VECTOR, POINT_MSG),
    (sc.dq_to_geometry_msgs_quaternion, sc.geometry_msgs_quaternion_to_dq, ROTATION, QUATERNION_MSG),
    (sc.dq_to_geometry_msgs_pose, sc.geometry_msgs_pose_to_dq, POSE,
     Pose(position=POINT_MSG, orientation=QUATERNION_MSG)),
], ids=["point", "quaternion", "pose"])
def test_one_dq(to_msg, to_dq, dq, msg):
    assert_msg(to_msg(dq), msg)
    assert_dq(to_dq(msg), dq)


@pytest.mark.parametrize("to_msg, to_dqs, msg", [
    (sc.dq_to_geometry_msgs_wrench, sc.geometry_msgs_wrench_to_dq,
     Wrench(force=VECTOR_MSG, torque=OTHER_VECTOR_MSG)),
    (sc.dq_to_geometry_msgs_twist, sc.geometry_msgs_twist_to_dq,
     Twist(linear=VECTOR_MSG, angular=OTHER_VECTOR_MSG)),
], ids=["wrench", "twist"])
def test_two_dqs(to_msg, to_dqs, msg):
    assert_msg(to_msg(VECTOR, OTHER_VECTOR), msg)
    first, second = to_dqs(msg)
    assert_dq(first, VECTOR)
    assert_dq(second, OTHER_VECTOR)


def test_quaternion_is_normalized():
    """Other nodes may send quaternions that are not normalized."""
    msg = Quaternion(w=2 * QUATERNION_MSG.w, x=2 * QUATERNION_MSG.x, z=2 * QUATERNION_MSG.z)
    assert_dq(sc.geometry_msgs_quaternion_to_dq(msg), ROTATION)


def test_stamped(node):
    pose = sc.dq_to_geometry_msgs_pose_stamped(POSE, node)
    assert_dq(sc.geometry_msgs_pose_stamped_to_dq(pose), POSE)
    wrench = sc.dq_to_geometry_msgs_wrench_stamped(VECTOR, OTHER_VECTOR, node)
    force, torque = sc.geometry_msgs_wrench_stamped_to_dq(wrench)
    assert_dq(force, VECTOR)
    assert_dq(torque, OTHER_VECTOR)

    now = node.get_clock().now().nanoseconds
    for msg in (pose, wrench):
        assert abs(now - Time.from_msg(msg.header.stamp).nanoseconds) < 5e9

    # The time comes from the node, so there is none without it
    assert sc.dq_to_geometry_msgs_pose_stamped(POSE).header.stamp.sec == 0


def test_float64():
    assert sc.double_to_std_msgs_float64(1.5).data == 1.5
    assert sc.std_msgs_float64_to_double(sc.double_to_std_msgs_float64(1.5)) == 1.5
