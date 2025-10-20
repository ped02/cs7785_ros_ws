from numbers import Number
from collections.abc import Mapping, Collection
from typing import Callable

import numpy as np

import rclpy
from rclpy.node import Node, SetParametersResult, Parameter, ParameterDescriptor
import rclpy.qos

from std_msgs.msg import Bool, Header
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Polygon, Point32

from robot_interfaces.msg import PolygonArrayStamped
from wachakorn_chase_object.ros_utils import (
    point_cloud_to_np,
    np_to_point_cloud,
)
from wachakorn_chase_object.parameter_utils import validate_positive_int


class WallInFront(Node):
    def __init__(self, **kwargs):
        super(WallInFront, self).__init__('wall_in_front_checker', **kwargs)

        # Parameters
        parameter_validator: Mapping[
            str, Callable[[Parameter], SetParametersResult]
        ] = {}

        def validate_parameters(
            parameters: Collection[Parameter],
        ) -> SetParametersResult:
            for parameter in parameters:
                validator = parameter_validator.get(parameter.name, None)

                if validator:
                    validate_result = validator(parameter)
                    if not validate_result.successful:
                        return validate_result

            return SetParametersResult(successful=True)

        self.add_on_set_parameters_callback(validate_parameters)

        roi_x_min_parameter_descriptor = ParameterDescriptor(
            description='ROI x min'
        )

        self.declare_parameter('roi_x_min', 0.3, roi_x_min_parameter_descriptor)

        roi_x_max_parameter_descriptor = ParameterDescriptor(
            description='ROI x max'
        )

        self.declare_parameter('roi_x_max', 0.9, roi_x_max_parameter_descriptor)

        roi_y_min_parameter_descriptor = ParameterDescriptor(
            description='ROI y min'
        )

        self.declare_parameter(
            'roi_y_min', -0.1, roi_y_min_parameter_descriptor
        )

        roi_y_max_parameter_descriptor = ParameterDescriptor(
            description='ROI y max'
        )

        self.declare_parameter('roi_y_max', 0.1, roi_y_max_parameter_descriptor)

        min_wall_points_parameter_descriptor = ParameterDescriptor(
            description='Min Wall Points'
        )

        self.declare_parameter(
            'min_wall_points', 5, min_wall_points_parameter_descriptor
        )
        parameter_validator['min_wall_points'] = validate_positive_int

        self.update_parameters()

        # Subscribers

        point_cloud_qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.point_cloud_subscriber = self.create_subscription(
            PointCloud,
            '/scan/point_cloud',
            self.process_point_cloud,
            point_cloud_qos_profile,
        )

        # Publisher
        self.wall_in_front_publisher = self.create_publisher(
            Bool, '/wall_in_front', 10
        )

        self.roi_point_cloud_publisher = self.create_publisher(
            PointCloud, '/wall_in_front/point_cloud', point_cloud_qos_profile
        )
        self.roi_publisher = self.create_publisher(
            PolygonArrayStamped, '/wall_in_front/roi', 10
        )

    def update_parameters(self):
        self.roi_x_min: Number = (
            self.get_parameter('roi_x_min').get_parameter_value().double_value
        )
        self.roi_x_max: Number = (
            self.get_parameter('roi_x_max').get_parameter_value().double_value
        )
        self.roi_y_min: Number = (
            self.get_parameter('roi_y_min').get_parameter_value().double_value
        )
        self.roi_y_max: Number = (
            self.get_parameter('roi_y_max').get_parameter_value().double_value
        )

        self.min_wall_points: int = (
            self.get_parameter('min_wall_points')
            .get_parameter_value()
            .integer_value
        )

    def process_point_cloud(self, message: PointCloud):
        frame_id = message.header.frame_id

        scan_points, scan_intensities = point_cloud_to_np(message)

        self.update_parameters()

        if len(scan_points) == 0:
            return

        roi_lower_bound = np.array([[self.roi_x_min, self.roi_y_min]])
        roi_upper_bound = np.array([[self.roi_x_max, self.roi_y_max]])

        roi_mask = np.logical_and(
            (roi_lower_bound < scan_points).all(axis=-1),
            (scan_points < roi_upper_bound).all(axis=-1),
        )

        roi_points = scan_points[roi_mask]
        roi_intensities = scan_intensities[roi_mask]

        wall_in_front = len(roi_points) > self.min_wall_points

        self.wall_in_front_publisher.publish(Bool(data=wall_in_front))

        roi_polygon = [
            (self.roi_x_min, self.roi_y_min),
            (self.roi_x_max, self.roi_y_min),
            (self.roi_x_max, self.roi_y_max),
            (self.roi_x_min, self.roi_y_max),
        ]

        roi_polygon_message = PolygonArrayStamped(
            header=Header(
                frame_id=frame_id, stamp=self.get_clock().now().to_msg()
            ),
            polygons=[
                Polygon(points=[Point32(x=x, y=y) for x, y in roi_polygon])
            ],
        )

        self.roi_publisher.publish(roi_polygon_message)

        point_cloud_message = np_to_point_cloud(
            roi_points,
            roi_intensities,
            header=Header(
                frame_id=frame_id, stamp=self.get_clock().now().to_msg()
            ),
        )

        self.roi_point_cloud_publisher.publish(point_cloud_message)


def main(args=None):
    rclpy.init(args=args)

    wall_in_front_node = WallInFront()

    # Spin Node
    rclpy.spin(wall_in_front_node)

    # Destroy node
    wall_in_front_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
