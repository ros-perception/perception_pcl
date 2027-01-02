// Copyright 2027 aarontran321
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "pcl_ros/transforms.hpp"

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{
Eigen::Matrix4f translation()
{
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  transform(0, 3) = 10.0f;
  transform(1, 3) = 20.0f;
  transform(2, 3) = 30.0f;
  return transform;
}
}  // namespace

TEST(TransformPointCloud2, cloudWithoutDistanceField)
{
  PointCloud2 in, out;
  sensor_msgs::PointCloud2Modifier modifier(in);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(3);
  sensor_msgs::PointCloud2Iterator<float> it_in(in, "x");
  for (int i = 0; i < 3; ++i, ++it_in) {
    it_in[0] = it_in[1] = it_in[2] = static_cast<float>(i);
  }

  pcl_ros::transformPointCloud(translation(), in, out);

  ASSERT_EQ(out.width * out.height, 3u);
  sensor_msgs::PointCloud2ConstIterator<float> it_out(out, "x");
  for (int i = 0; i < 3; ++i, ++it_out) {
    EXPECT_FLOAT_EQ(it_out[0], i + 10.0f);
    EXPECT_FLOAT_EQ(it_out[1], i + 20.0f);
    EXPECT_FLOAT_EQ(it_out[2], i + 30.0f);
  }
}

// A point beyond the maximum range has x = NaN and its real x value in the distance field.
TEST(TransformPointCloud2, maxRangePointKeepsDistance)
{
  PointCloud2 in, out;
  sensor_msgs::PointCloud2Modifier modifier(in);
  modifier.setPointCloud2Fields(
    4, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32,
    "z", 1, PointField::FLOAT32, "distance", 1, PointField::FLOAT32);
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> it_in(in, "x");
  it_in[0] = std::numeric_limits<float>::quiet_NaN();
  it_in[1] = 1.0f;
  it_in[2] = 2.0f;
  it_in[3] = 5.0f;

  pcl_ros::transformPointCloud(translation(), in, out);

  sensor_msgs::PointCloud2ConstIterator<float> it_out(out, "x");
  EXPECT_TRUE(std::isnan(it_out[0]));
  EXPECT_FLOAT_EQ(it_out[1], 21.0f);
  EXPECT_FLOAT_EQ(it_out[2], 32.0f);
  EXPECT_FLOAT_EQ(it_out[3], 15.0f);
}
