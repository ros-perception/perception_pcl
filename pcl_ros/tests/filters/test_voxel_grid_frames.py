# SPDX-License-Identifier: BSD-3-Clause

import unittest

from geometry_msgs.msg import TransformStamped
import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.markers
from launch_testing_ros import WaitForTopics
import pytest
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='pcl_ros',
            executable='filter_voxel_grid_node',
            namespace='voxel_grid_frames',
            parameters=[{
                'input_frame': 'voxel_base',
                'output_frame': 'voxel_map',
                'min_points_per_voxel': 1,
                'filter_field_name': 'z',
                'filter_limit_min': 0.0,
                'filter_limit_max': 1.0,
            }],
        ),
        launch_testing.actions.ReadyToTest(),
    ])


def publish_cloud(node):
    sensor = TransformStamped()
    sensor.header.frame_id = 'voxel_base'
    sensor.child_frame_id = 'voxel_sensor'
    sensor.transform.translation.z = 2.0
    base = TransformStamped()
    base.header.frame_id = 'voxel_map'
    base.child_frame_id = 'voxel_base'
    base.transform.translation.x = 4.0
    StaticTransformBroadcaster(node).sendTransform([sensor, base])

    # Only the first point is inside the z limits in voxel_base. Filtering
    # in the sensor frame would keep the second point instead.
    header = Header(frame_id='voxel_sensor')
    header.stamp.sec = 1
    cloud = point_cloud2.create_cloud_xyz32(
        header, [(1.0, 0.0, -1.5), (2.0, 0.0, 0.5)])
    publisher = node.create_publisher(PointCloud2, '/voxel_grid_frames/input', 1)
    # The filter subscribes lazily once its output has a subscriber.
    node.create_timer(0.1, lambda: publisher.publish(cloud))


class TestVoxelGridFrames(unittest.TestCase):

    def test_filter_in_base_and_publish_in_map(self):
        topic = '/voxel_grid_frames/output'
        waiter = WaitForTopics([(topic, PointCloud2)], trigger=publish_cloud)
        self.addCleanup(waiter.shutdown)
        self.assertTrue(waiter.wait(), 'No filtered point cloud received')
        output = waiter.received_messages(topic)[0]
        self.assertEqual(output.header.frame_id, 'voxel_map')
        self.assertEqual(output.header.stamp.sec, 1)
        points = point_cloud2.read_points_list(output, field_names=['x', 'y', 'z'])
        self.assertEqual(points, [(5.0, 0.0, 0.5)])
