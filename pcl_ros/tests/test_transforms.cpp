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
#include <pcl/point_types.h>

#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/time.hpp>
#include <tf2_ros/buffer.hpp>

#include "pcl_ros/transforms.hpp"

namespace
{
void addTransform(tf2_ros::Buffer & buffer, const std::string & child, int sec, double x)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.header.stamp.sec = sec;
  transform.child_frame_id = child;
  transform.transform.translation.x = x;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(buffer.setTransform(transform, "test"));
}
}  // namespace

// The robot moves from x = 1 to x = 3 between the time of the cloud and the target time.
class TransformAtTargetTime : public ::testing::Test
{
protected:
  void SetUp() override
  {
    addTransform(buffer_, "base", 1, 1.0);
    addTransform(buffer_, "base", 2, 3.0);
    cloud_in_.header.frame_id = "base";
    cloud_in_.header.stamp = 1000000;  // microseconds
    cloud_in_.resize(1);
    cloud_in_[0].x = 5.0f;
    cloud_in_[0].normal_z = 1.0f;
  }

  void checkOutput()
  {
    EXPECT_EQ(cloud_out_.header.frame_id, "base");
    EXPECT_EQ(cloud_out_.header.stamp, 2000000u);
    ASSERT_EQ(cloud_out_.size(), 1u);
    EXPECT_FLOAT_EQ(cloud_out_[0].x, 3.0f);
  }

  tf2_ros::Buffer buffer_{std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)};
  const rclcpp::Time target_time_{2, 0, RCL_ROS_TIME};
  pcl::PointCloud<pcl::PointNormal> cloud_in_;
  pcl::PointCloud<pcl::PointNormal> cloud_out_;
};

TEST_F(TransformAtTargetTime, pointCloudHasTargetFrameAndTime)
{
  ASSERT_TRUE(
    pcl_ros::transformPointCloud("base", target_time_, cloud_in_, "map", cloud_out_, buffer_));
  checkOutput();
}

TEST_F(TransformAtTargetTime, pointCloudWithNormalsHasTargetFrameAndTime)
{
  ASSERT_TRUE(
    pcl_ros::transformPointCloudWithNormals(
      "base", target_time_, cloud_in_, "map", cloud_out_, buffer_));
  checkOutput();
}
