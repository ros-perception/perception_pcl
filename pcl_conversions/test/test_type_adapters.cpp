/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2026, Open Source Robotics Foundation, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above
 *    copyright notice, this list of conditions and the following
 *    disclaimer in the documentation and/or other materials provided
 *    with the distribution.
 *  * Neither the name of the copyright holder(s) nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <pcl/PCLImage.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/PCLPointField.h>
#include <pcl/PointIndices.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include <pcl_msgs/msg/point_indices.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "pcl_conversions/pcl_conversions.h"
#include "pcl_conversions/type_adapters.hpp"

namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

using PCLPointCloud2Adapter = rclcpp::TypeAdapter<pcl::PCLPointCloud2, PointCloud2>;
using PointIndicesAdapter = rclcpp::TypeAdapter<pcl::PointIndices, pcl_msgs::msg::PointIndices>;
using PCLImageAdapter = rclcpp::TypeAdapter<pcl::PCLImage, sensor_msgs::msg::Image>;
using PCLPointFieldAdapter = rclcpp::TypeAdapter<pcl::PCLPointField, PointField>;
using XYZCloud = pcl::PointCloud<pcl::PointXYZ>;
using XYZCloudAdapter = rclcpp::TypeAdapter<XYZCloud, PointCloud2>;

// 2 rows of 3 points with fields x, y, z; point i is (i, 10 + i, 20 + i).
pcl::PCLPointCloud2 makeRawCloud()
{
  pcl::PCLPointCloud2 pc;
  pc.header.stamp = 1234567;  // microseconds
  pc.header.frame_id = "pcl_frame";
  pc.height = 2;
  pc.width = 3;
  pc.point_step = 12;
  pc.row_step = 36;
  pc.is_bigendian = false;
  pc.is_dense = false;
  const char * names[3] = {"x", "y", "z"};
  pc.fields.resize(3);
  for (std::uint32_t i = 0; i < 3; ++i) {
    pc.fields[i].name = names[i];
    pc.fields[i].offset = 4 * i;
    pc.fields[i].datatype = pcl::PCLPointField::FLOAT32;
    pc.fields[i].count = 1;
  }
  pc.data.resize(pc.row_step * pc.height);
  for (std::uint32_t p = 0; p < 6; ++p) {
    const float xyz[3] = {
      static_cast<float>(p), static_cast<float>(10 + p), static_cast<float>(20 + p)};
    std::memcpy(&pc.data[p * 12], xyz, sizeof(xyz));
  }
  return pc;
}

XYZCloud makeXYZCloud(std::uint32_t width, std::uint32_t height)
{
  XYZCloud cloud;
  cloud.width = width;
  cloud.height = height;
  cloud.resize(static_cast<std::size_t>(width) * height);
  cloud.header.stamp = 1234567;
  cloud.header.frame_id = "pcl_frame";
  cloud.is_dense = false;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    cloud[i].x = static_cast<float>(i);
    cloud[i].y = static_cast<float>(10 + i);
    cloud[i].z = static_cast<float>(20 + i);
  }
  return cloud;
}

pcl::PointIndices makeIndices()
{
  pcl::PointIndices indices;
  indices.header.stamp = 1234567;
  indices.header.frame_id = "pcl_frame";
  indices.indices = {3, 1, 4, 1, 5};
  return indices;
}

pcl::PCLImage makeImage()
{
  pcl::PCLImage image;
  image.header.stamp = 1234567;
  image.header.frame_id = "pcl_frame";
  image.height = 2;
  image.width = 3;
  image.encoding = "rgb8";
  image.is_bigendian = false;
  image.step = 9;
  image.data.resize(18);
  for (std::size_t i = 0; i < image.data.size(); ++i) {
    image.data[i] = static_cast<std::uint8_t>(i * 7);
  }
  return image;
}

pcl::PCLPointField makeField()
{
  pcl::PCLPointField field;
  field.name = "intensity";
  field.offset = 12;
  field.datatype = pcl::PCLPointField::FLOAT32;
  field.count = 1;
  return field;
}

}  // namespace

TEST(PCLPointCloud2AdapterTest, RoundTrip)
{
  const pcl::PCLPointCloud2 source = makeRawCloud();
  PointCloud2 msg;
  PCLPointCloud2Adapter::convert_to_ros_message(source, msg);
  pcl::PCLPointCloud2 back;
  PCLPointCloud2Adapter::convert_to_custom(msg, back);

  EXPECT_EQ(back.header.stamp, source.header.stamp);
  EXPECT_EQ(back.header.frame_id, source.header.frame_id);
  EXPECT_EQ(back.height, source.height);
  EXPECT_EQ(back.width, source.width);
  EXPECT_EQ(back.point_step, source.point_step);
  EXPECT_EQ(back.row_step, source.row_step);
  EXPECT_EQ(back.is_dense, source.is_dense);
  EXPECT_EQ(back.data, source.data);
  ASSERT_EQ(back.fields.size(), source.fields.size());
  for (std::size_t i = 0; i < source.fields.size(); ++i) {
    EXPECT_EQ(back.fields[i].name, source.fields[i].name);
    EXPECT_EQ(back.fields[i].offset, source.fields[i].offset);
    EXPECT_EQ(back.fields[i].datatype, source.fields[i].datatype);
    EXPECT_EQ(back.fields[i].count, source.fields[i].count);
  }
}

TEST(PointCloudAdapterTest, RoundTripOrganizedCloud)
{
  const XYZCloud source = makeXYZCloud(4, 3);
  PointCloud2 msg;
  XYZCloudAdapter::convert_to_ros_message(source, msg);
  XYZCloud back;
  XYZCloudAdapter::convert_to_custom(msg, back);

  EXPECT_EQ(back.header.frame_id, source.header.frame_id);
  EXPECT_EQ(back.header.stamp, source.header.stamp);
  EXPECT_EQ(back.width, source.width);
  EXPECT_EQ(back.height, source.height);
  EXPECT_EQ(back.is_dense, source.is_dense);
  ASSERT_EQ(back.size(), source.size());
  for (std::size_t i = 0; i < source.size(); ++i) {
    EXPECT_EQ(back[i].x, source[i].x);
    EXPECT_EQ(back[i].y, source[i].y);
    EXPECT_EQ(back[i].z, source[i].z);
  }
}

TEST(PointIndicesAdapterTest, ConvertAndRoundTrip)
{
  const pcl::PointIndices source = makeIndices();
  pcl_msgs::msg::PointIndices msg;
  PointIndicesAdapter::convert_to_ros_message(source, msg);
  EXPECT_EQ(msg.header.frame_id, "pcl_frame");
  EXPECT_EQ(msg.header.stamp.sec, 1);
  EXPECT_EQ(msg.header.stamp.nanosec, 234567000u);
  EXPECT_EQ(msg.indices, (std::vector<std::int32_t>{3, 1, 4, 1, 5}));

  pcl::PointIndices back;
  PointIndicesAdapter::convert_to_custom(msg, back);
  EXPECT_EQ(back.header.frame_id, "pcl_frame");
  EXPECT_EQ(back.header.stamp, 1234567u);
  EXPECT_EQ(back.indices, source.indices);
}

TEST(PCLImageAdapterTest, ConvertAndRoundTrip)
{
  const pcl::PCLImage source = makeImage();
  sensor_msgs::msg::Image msg;
  PCLImageAdapter::convert_to_ros_message(source, msg);
  EXPECT_EQ(msg.header.frame_id, "pcl_frame");
  EXPECT_EQ(msg.header.stamp.sec, 1);
  EXPECT_EQ(msg.header.stamp.nanosec, 234567000u);
  EXPECT_EQ(msg.height, 2u);
  EXPECT_EQ(msg.width, 3u);
  EXPECT_EQ(msg.encoding, "rgb8");
  EXPECT_FALSE(msg.is_bigendian);
  EXPECT_EQ(msg.step, 9u);
  EXPECT_EQ(msg.data, source.data);

  pcl::PCLImage back;
  PCLImageAdapter::convert_to_custom(msg, back);
  EXPECT_EQ(back.header.frame_id, "pcl_frame");
  EXPECT_EQ(back.header.stamp, 1234567u);
  EXPECT_EQ(back.height, 2u);
  EXPECT_EQ(back.width, 3u);
  EXPECT_EQ(back.encoding, "rgb8");
  EXPECT_EQ(back.step, 9u);
  EXPECT_EQ(back.data, source.data);
}

TEST(PCLPointFieldAdapterTest, ConvertAndRoundTrip)
{
  const pcl::PCLPointField source = makeField();
  PointField msg;
  PCLPointFieldAdapter::convert_to_ros_message(source, msg);
  EXPECT_EQ(msg.name, "intensity");
  EXPECT_EQ(msg.offset, 12u);
  EXPECT_EQ(msg.datatype, PointField::FLOAT32);
  EXPECT_EQ(msg.count, 1u);

  pcl::PCLPointField back;
  PCLPointFieldAdapter::convert_to_custom(msg, back);
  EXPECT_EQ(back.name, "intensity");
  EXPECT_EQ(back.offset, 12u);
  EXPECT_EQ(back.datatype, pcl::PCLPointField::FLOAT32);
  EXPECT_EQ(back.count, 1u);
}

class IntraProcessAdapterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    const std::string suffix =
      std::string(::testing::UnitTest::GetInstance()->current_test_info()->name());
    topic_ = "/type_adapter_test_" + suffix;
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(intra_process_);
    pub_node_ = std::make_shared<rclcpp::Node>("adapter_pub_" + suffix, options);
    sub_node_ = std::make_shared<rclcpp::Node>("adapter_sub_" + suffix, options);
    executor_.add_node(pub_node_);
    executor_.add_node(sub_node_);
  }

  template<typename Predicate>
  bool spinUntil(Predicate done)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return done();
  }

  // The same object must arrive when both ends use the adapter: no conversion took place.
  template<typename Adapter>
  void expectSameObjectDelivered(typename Adapter::custom_type sample)
  {
    using Custom = typename Adapter::custom_type;
    auto pub = pub_node_->create_publisher<Adapter>(topic_, 10);
    std::unique_ptr<Custom> received;
    auto sub = sub_node_->create_subscription<Adapter>(
      topic_, 10, [&](std::unique_ptr<Custom> msg) {received = std::move(msg);});

    auto sent = std::make_unique<Custom>(std::move(sample));
    const Custom * sent_address = sent.get();
    pub->publish(std::move(sent));

    ASSERT_TRUE(spinUntil([&] {return received != nullptr;}));
    EXPECT_EQ(received.get(), sent_address);
  }

  bool intra_process_ = true;
  std::string topic_;
  rclcpp::Node::SharedPtr pub_node_;
  rclcpp::Node::SharedPtr sub_node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

// Both ends use the custom type: the very same object must arrive, which is only possible if no
// conversion took place.
TEST_F(IntraProcessAdapterTest, PCLPointCloud2IsDeliveredWithoutConversion)
{
  auto pub = pub_node_->create_publisher<PCLPointCloud2Adapter>(topic_, 10);
  std::unique_ptr<pcl::PCLPointCloud2> received;
  auto sub = sub_node_->create_subscription<PCLPointCloud2Adapter>(
    topic_, 10, [&](std::unique_ptr<pcl::PCLPointCloud2> msg) {received = std::move(msg);});

  auto sent = std::make_unique<pcl::PCLPointCloud2>(makeRawCloud());
  const pcl::PCLPointCloud2 * sent_address = sent.get();
  const std::uint8_t * sent_data = sent->data.data();
  pub->publish(std::move(sent));

  ASSERT_TRUE(spinUntil([&] {return received != nullptr;}));
  EXPECT_EQ(received.get(), sent_address);
  EXPECT_EQ(received->data.data(), sent_data);
  EXPECT_EQ(received->header.frame_id, "pcl_frame");
}

// With the adapter on both ends the very object that was published is delivered.
TEST_F(IntraProcessAdapterTest, PointCloudIsDeliveredWithoutConversion)
{
  auto pub = pub_node_->create_publisher<XYZCloudAdapter>(topic_, 10);
  std::unique_ptr<XYZCloud> received;
  auto sub = sub_node_->create_subscription<XYZCloudAdapter>(
    topic_, 10, [&](std::unique_ptr<XYZCloud> cloud) {received = std::move(cloud);});

  auto sent = std::make_unique<XYZCloud>(makeXYZCloud(4, 1));
  const XYZCloud * sent_address = sent.get();
  const pcl::PointXYZ * sent_points = sent->points.data();
  pub->publish(std::move(sent));

  ASSERT_TRUE(spinUntil([&] {return received != nullptr;}));
  EXPECT_EQ(received.get(), sent_address);
  EXPECT_EQ(received->points.data(), sent_points);
}

// Custom type in, plain message out: this goes through convert_to_ros_message.
TEST_F(IntraProcessAdapterTest, AdaptedPublisherToPlainSubscription)
{
  auto pub = pub_node_->create_publisher<XYZCloudAdapter>(topic_, 10);
  std::unique_ptr<PointCloud2> received;
  auto sub = sub_node_->create_subscription<PointCloud2>(
    topic_, 10, [&](std::unique_ptr<PointCloud2> msg) {received = std::move(msg);});

  pub->publish(std::make_unique<XYZCloud>(makeXYZCloud(3, 2)));

  ASSERT_TRUE(spinUntil([&] {return received != nullptr;}));
  EXPECT_EQ(received->header.frame_id, "pcl_frame");
  EXPECT_EQ(received->width, 3u);
  EXPECT_EQ(received->height, 2u);
  sensor_msgs::PointCloud2ConstIterator<float> z(*received, "z");
  for (int i = 0; i < 6; ++i, ++z) {
    EXPECT_EQ(*z, static_cast<float>(20 + i));
  }
}

// Plain message in, custom type out: this goes through convert_to_custom.
TEST_F(IntraProcessAdapterTest, PlainPublisherToAdaptedSubscription)
{
  auto pub = pub_node_->create_publisher<PointCloud2>(topic_, 10);
  std::unique_ptr<XYZCloud> received;
  auto sub = sub_node_->create_subscription<XYZCloudAdapter>(
    topic_, 10, [&](std::unique_ptr<XYZCloud> cloud) {received = std::move(cloud);});

  PointCloud2 msg;
  XYZCloudAdapter::convert_to_ros_message(makeXYZCloud(3, 2), msg);
  pub->publish(msg);

  ASSERT_TRUE(spinUntil([&] {return received != nullptr;}));
  EXPECT_EQ(received->header.frame_id, "pcl_frame");
  EXPECT_EQ(received->width, 3u);
  EXPECT_EQ(received->height, 2u);
  ASSERT_EQ(received->size(), 6u);
  EXPECT_EQ((*received)[5].z, 25.0f);
}

// Two adapted subscriptions: rclcpp copies the cloud for the extra one.
TEST_F(IntraProcessAdapterTest, PointCloudWithTwoAdaptedSubscriptions)
{
  auto pub = pub_node_->create_publisher<XYZCloudAdapter>(topic_, 10);
  std::unique_ptr<XYZCloud> first;
  std::unique_ptr<XYZCloud> second;
  auto sub1 = sub_node_->create_subscription<XYZCloudAdapter>(
    topic_, 10, [&](std::unique_ptr<XYZCloud> cloud) {first = std::move(cloud);});
  auto sub2 = sub_node_->create_subscription<XYZCloudAdapter>(
    topic_, 10, [&](std::unique_ptr<XYZCloud> cloud) {second = std::move(cloud);});

  pub->publish(std::make_unique<XYZCloud>(makeXYZCloud(3, 2)));

  ASSERT_TRUE(spinUntil([&] {return first != nullptr && second != nullptr;}));
  EXPECT_NE(first.get(), second.get());
  ASSERT_EQ(first->size(), 6u);
  ASSERT_EQ(second->size(), 6u);
  EXPECT_EQ((*first)[5].z, 25.0f);
  EXPECT_EQ((*second)[5].z, 25.0f);
}

TEST_F(IntraProcessAdapterTest, PointIndicesSameObjectDelivered)
{
  expectSameObjectDelivered<PointIndicesAdapter>(makeIndices());
}

TEST_F(IntraProcessAdapterTest, PCLImageSameObjectDelivered)
{
  expectSameObjectDelivered<PCLImageAdapter>(makeImage());
}

TEST_F(IntraProcessAdapterTest, PCLPointFieldSameObjectDelivered)
{
  expectSameObjectDelivered<PCLPointFieldAdapter>(makeField());
}

// Without intra-process the data goes through the middleware and is converted on both sides.
class InterProcessAdapterTest : public IntraProcessAdapterTest
{
protected:
  InterProcessAdapterTest() {intra_process_ = false;}
};

TEST_F(InterProcessAdapterTest, PointCloudIsDeliveredThroughMiddleware)
{
  auto pub = pub_node_->create_publisher<XYZCloudAdapter>(topic_, 10);
  std::unique_ptr<XYZCloud> received;
  auto sub = sub_node_->create_subscription<XYZCloudAdapter>(
    topic_, 10, [&](std::unique_ptr<XYZCloud> cloud) {received = std::move(cloud);});

  ASSERT_TRUE(spinUntil([&] {return pub->get_subscription_count() > 0;}));
  pub->publish(std::make_unique<XYZCloud>(makeXYZCloud(3, 2)));

  ASSERT_TRUE(spinUntil([&] {return received != nullptr;}));
  EXPECT_EQ(received->header.frame_id, "pcl_frame");
  EXPECT_EQ(received->header.stamp, 1234567u);
  ASSERT_EQ(received->size(), 6u);
  EXPECT_EQ((*received)[4].y, 14.0f);
}
