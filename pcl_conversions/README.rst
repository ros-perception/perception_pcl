pcl_conversions
===============

This package provides conversions from PCL data types and ROS message types.


Code & tickets
--------------

.. Build status: |Build Status|

.. .. |Build Status| image:: https://secure.travis-ci.org/ros-perception/pcl_conversions.png
   :target: http://travis-ci.org/ros-perception/pcl_conversions

+-----------------+------------------------------------------------------------+
| pcl_conversions | http://ros.org/wiki/pcl_conversions                        |
+-----------------+------------------------------------------------------------+
| Issues          | http://github.com/ros-perception/perception_pcl/issues    |
+-----------------+------------------------------------------------------------+
.. | Documentation   | http://ros-perception.github.com/pcl_conversions/doc       |
.. +-----------------+------------------------------------------------------------+


Type adapters
-------------

``pcl_conversions/type_adapters.hpp`` provides ``rclcpp::TypeAdapter`` specializations so that a
publisher or subscription can use a PCL type directly while the topic keeps its ROS message type:

==========================  ===================================
PCL type                    ROS message
==========================  ===================================
``pcl::PCLPointCloud2``     ``sensor_msgs::msg::PointCloud2``
``pcl::PointCloud<PointT>`` ``sensor_msgs::msg::PointCloud2``
``pcl::PointIndices``       ``pcl_msgs::msg::PointIndices``
``pcl::PCLImage``           ``sensor_msgs::msg::Image``
``pcl::PCLPointField``      ``sensor_msgs::msg::PointField``
==========================  ===================================

.. code-block:: cpp

   #include "pcl_conversions/type_adapters.hpp"

   using Adapter = rclcpp::TypeAdapter<
     pcl::PointCloud<pcl::PointXYZ>, sensor_msgs::msg::PointCloud2>;
   auto pub = node->create_publisher<Adapter>("cloud", 10);
   pub->publish(std::make_unique<pcl::PointCloud<pcl::PointXYZ>>(cloud));

With intra-process communication and the same adapted type on both ends no conversion happens at
all. Otherwise the conversions are the ones from ``pcl_conversions.h``: the time stamp keeps only
microseconds (the resolution of ``pcl::PCLHeader``), ``header.seq`` is not kept, and a message that
lacks a field of ``PointT`` leaves that field at its default value.

``pcl::PointCloud<PointT>`` needs a PCL built with C++17 or newer (PCL 1.15 and later by default).
Older PCL versions give ``pcl::PointCloud`` its own aligned ``operator new``, which rclcpp does not
match when it creates the received message, and the build stops with a ``static_assert``. See the
header for details.
