/*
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
*/
/**
 * @file test_conversions.cpp
 * @brief Tests for the C++ conversions. The Python ones are separate code, see test_conversions.py.
 */
#include <gtest/gtest.h>

#include <cmath>

#include <sas_conversions/sas_conversions.hpp>

namespace
{
const DQ VECTOR = 1 * i_ - 2 * j_ + 3 * k_;
const DQ OTHER_VECTOR = 4 * i_ + 5 * j_ - 6 * k_;
const DQ ROTATION = cos(0.3) + sin(0.3) * (0.6 * i_ - 0.8 * k_);
const DQ POSE = ROTATION + 0.5 * E_ * VECTOR * ROTATION;

void expect_close(const DQ& actual, const DQ& expected)
{
    EXPECT_LT((actual.q - expected.q).norm(), 1e-12) << actual << " instead of " << expected;
}

template <typename MessageT>
void expect_xyz(const MessageT& msg, const double& x, const double& y, const double& z)
{
    EXPECT_NEAR(msg.x, x, 1e-12);
    EXPECT_NEAR(msg.y, y, 1e-12);
    EXPECT_NEAR(msg.z, z, 1e-12);
}

template <typename MessageT>
void expect_stamped_now(const MessageT& msg)
{
    EXPECT_NEAR((rclcpp::Clock().now() - rclcpp::Time(msg.header.stamp, RCL_SYSTEM_TIME)).seconds(), 0.0, 5.0);
}
}  // namespace

TEST(Conversions, Point)
{
    const auto msg = sas::dq_to_geometry_msgs_point(VECTOR);
    expect_xyz(msg, 1, -2, 3);
    expect_close(sas::geometry_msgs_point_to_dq(msg), VECTOR);

    const auto stamped = sas::dq_to_geometry_msgs_point_stamped(VECTOR);
    expect_xyz(stamped.point, 1, -2, 3);
    expect_stamped_now(stamped);
    expect_close(sas::geometry_msgs_point_stamped_to_dq(stamped), VECTOR);
}

TEST(Conversions, Quaternion)
{
    auto msg = sas::dq_to_geometry_msgs_quaternion(ROTATION);
    EXPECT_DOUBLE_EQ(msg.w, cos(0.3));
    expect_xyz(msg, 0.6 * sin(0.3), 0, -0.8 * sin(0.3));
    expect_close(sas::geometry_msgs_quaternion_to_dq(msg), ROTATION);

    // Other nodes may send quaternions that are not normalized
    msg.w *= 2;
    msg.x *= 2;
    msg.z *= 2;
    expect_close(sas::geometry_msgs_quaternion_to_dq(msg), ROTATION);
}

TEST(Conversions, Pose)
{
    const auto msg = sas::dq_to_geometry_msgs_pose(POSE);
    expect_xyz(msg.position, 1, -2, 3);
    EXPECT_NEAR(msg.orientation.w, cos(0.3), 1e-12);
    expect_xyz(msg.orientation, 0.6 * sin(0.3), 0, -0.8 * sin(0.3));
    expect_close(sas::geometry_msgs_pose_to_dq(msg), POSE);

    const auto stamped = sas::dq_to_geometry_msgs_pose_stamped(POSE);
    EXPECT_EQ(stamped.pose, msg);
    expect_stamped_now(stamped);
    expect_close(sas::geometry_msgs_pose_stamped_to_dq(stamped), POSE);
}

// The results are output parameters, so the conversions must overwrite all of what they held before.
TEST(Conversions, Wrench)
{
    const auto msg = sas::dq_to_geometry_msgs_wrench(VECTOR, OTHER_VECTOR);
    expect_xyz(msg.force, 1, -2, 3);
    expect_xyz(msg.torque, 4, 5, -6);
    DQ force = POSE;
    DQ torque = POSE;
    sas::geometry_msgs_wrench_to_dq(msg, force, torque);
    expect_close(force, VECTOR);
    expect_close(torque, OTHER_VECTOR);

    const auto stamped = sas::dq_to_geometry_msgs_wrench_stamped(OTHER_VECTOR, VECTOR);
    expect_stamped_now(stamped);
    sas::geometry_msgs_wrench_stamped_to_dq(stamped, force, torque);
    expect_close(force, OTHER_VECTOR);
    expect_close(torque, VECTOR);
}

TEST(Conversions, Twist)
{
    const auto msg = sas::dq_to_geometry_msgs_twist(VECTOR, OTHER_VECTOR);
    expect_xyz(msg.linear, 1, -2, 3);
    expect_xyz(msg.angular, 4, 5, -6);
    DQ linear = POSE;
    DQ angular = POSE;
    sas::geometry_msgs_twist_to_dq(msg, linear, angular);
    expect_close(linear, VECTOR);
    expect_close(angular, OTHER_VECTOR);
}

TEST(Conversions, Primitives)
{
    EXPECT_EQ(sas::double_to_std_msgs_float64(1.5).data, 1.5);
    EXPECT_EQ(sas::std_msgs_float64_to_double(sas::double_to_std_msgs_float64(1.5)), 1.5);
    for (const bool value : {false, true})
    {
        EXPECT_EQ(sas::bool_to_std_msgs_bool(value).data, value);
        EXPECT_EQ(sas::std_msgs_bool_to_bool(sas::bool_to_std_msgs_bool(value)), value);
    }
}
