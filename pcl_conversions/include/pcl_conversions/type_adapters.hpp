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

#ifndef PCL_CONVERSIONS__TYPE_ADAPTERS_HPP_
#define PCL_CONVERSIONS__TYPE_ADAPTERS_HPP_

/**
 * rclcpp type adapters for PCL types:
 *
 *   pcl::PCLPointCloud2      <=> sensor_msgs::msg::PointCloud2
 *   std::shared_ptr<const pcl::PointCloud<PointT>>  <=> sensor_msgs::msg::PointCloud2
 *   pcl::PointIndices        <=> pcl_msgs::msg::PointIndices
 *   pcl::PCLImage            <=> sensor_msgs::msg::Image
 *   pcl::PCLPointField       <=> sensor_msgs::msg::PointField
 *
 * A type adapter lets a publisher or subscription work with a PCL type directly while the
 * topic stays a plain ROS message. With intra-process communication enabled
 * and the same adapted type on both ends, the object is handed over without any conversion.
 * Otherwise it is converted once per side, with the functions from pcl_conversions.h.
 *
 *   using Adapter = rclcpp::TypeAdapter<
 *     std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>>, sensor_msgs::msg::PointCloud2>;
 *   auto pub = node->create_publisher<Adapter>("cloud", 10);
 *   auto sub = node->create_subscription<Adapter>(
 *     "cloud", 10, [](const std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>> & cloud) {...});
 *
 * This header is not included by pcl_conversions.h, include it where it is needed.
 *
 * Things to know:
 *  - The conversion is the one done by pcl_conversions.h. For pcl::PointCloud<PointT> that is
 *    pcl::fromROSMsg / pcl::toROSMsg: fields of the message that PointT does not have are
 *    dropped, and fields of PointT that the message does not have are left at their default
 *    value (PCL prints a warning). Nothing throws.
 *  - pcl::PCLHeader keeps the stamp in microseconds, so a conversion loses sub-microsecond
 *    precision (the converters in pcl_conversions.h decide whether that rounds or truncates). header.seq is not kept, and neither are
 *    sensor_origin_ / sensor_orientation_ of pcl::PointCloud. An object that is passed through
 *    intra-process communication without conversion keeps all of it.
 *  - pcl::PointCloud<PointT> is adapted as std::shared_ptr<const pcl::PointCloud<PointT>>,
 *    PCL's ConstPtr. Adapting the cloud itself would make rclcpp allocate it with std::allocator
 *    and free it with PCL's aligned operator delete, which crashes in code built with AVX. With
 *    the pointer, rclcpp only handles the pointer and the cloud is created by pcl::make_shared.
 *    The pointer is shared between intra-process subscribers, so treat the cloud as read-only.
 *    A null pointer cannot be published (std::invalid_argument).
 *  - The PCL types have no std_msgs/Header, so message_filters synchronizers and tf2 message
 *    filters cannot read their stamp or frame_id. Do not use adapted PCL types with them.
 */

#include <pcl/PCLImage.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/PCLPointField.h>
#include <pcl/PointIndices.h>
#include <pcl/memory.h>
#include <pcl/point_cloud.h>

#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include <pcl_msgs/msg/point_indices.hpp>
#include <rclcpp/type_adapter.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "pcl_conversions/pcl_conversions.h"

template<>
struct rclcpp::TypeAdapter<pcl::PCLPointCloud2, sensor_msgs::msg::PointCloud2>
{
  using is_specialized = std::true_type;
  using custom_type = pcl::PCLPointCloud2;
  using ros_message_type = sensor_msgs::msg::PointCloud2;

  static void convert_to_ros_message(const custom_type & source, ros_message_type & destination)
  {
    pcl_conversions::fromPCL(source, destination);
  }

  static void convert_to_custom(const ros_message_type & source, custom_type & destination)
  {
    pcl_conversions::toPCL(source, destination);
  }
};

template<typename PointT>
struct rclcpp::TypeAdapter<std::shared_ptr<const pcl::PointCloud<PointT>>,
  sensor_msgs::msg::PointCloud2>
{
  using is_specialized = std::true_type;
  using custom_type = std::shared_ptr<const pcl::PointCloud<PointT>>;
  using ros_message_type = sensor_msgs::msg::PointCloud2;

  static void convert_to_ros_message(const custom_type & source, ros_message_type & destination)
  {
    if (!source) {
      throw std::invalid_argument("cannot publish a null pcl::PointCloud pointer");
    }
    pcl::toROSMsg(*source, destination);
  }

  static void convert_to_custom(const ros_message_type & source, custom_type & destination)
  {
    auto cloud = pcl::make_shared<pcl::PointCloud<PointT>>();
    pcl::fromROSMsg(source, *cloud);
    destination = std::move(cloud);
  }
};

template<>
struct rclcpp::TypeAdapter<pcl::PointIndices, pcl_msgs::msg::PointIndices>
{
  using is_specialized = std::true_type;
  using custom_type = pcl::PointIndices;
  using ros_message_type = pcl_msgs::msg::PointIndices;

  static void convert_to_ros_message(const custom_type & source, ros_message_type & destination)
  {
    pcl_conversions::fromPCL(source, destination);
  }

  static void convert_to_custom(const ros_message_type & source, custom_type & destination)
  {
    pcl_conversions::toPCL(source, destination);
  }
};

template<>
struct rclcpp::TypeAdapter<pcl::PCLImage, sensor_msgs::msg::Image>
{
  using is_specialized = std::true_type;
  using custom_type = pcl::PCLImage;
  using ros_message_type = sensor_msgs::msg::Image;

  static void convert_to_ros_message(const custom_type & source, ros_message_type & destination)
  {
    pcl_conversions::fromPCL(source, destination);
  }

  static void convert_to_custom(const ros_message_type & source, custom_type & destination)
  {
    pcl_conversions::toPCL(source, destination);
  }
};

template<>
struct rclcpp::TypeAdapter<pcl::PCLPointField, sensor_msgs::msg::PointField>
{
  using is_specialized = std::true_type;
  using custom_type = pcl::PCLPointField;
  using ros_message_type = sensor_msgs::msg::PointField;

  static void convert_to_ros_message(const custom_type & source, ros_message_type & destination)
  {
    pcl_conversions::fromPCL(source, destination);
  }

  static void convert_to_custom(const ros_message_type & source, custom_type & destination)
  {
    pcl_conversions::toPCL(source, destination);
  }
};

#endif  // PCL_CONVERSIONS__TYPE_ADAPTERS_HPP_
