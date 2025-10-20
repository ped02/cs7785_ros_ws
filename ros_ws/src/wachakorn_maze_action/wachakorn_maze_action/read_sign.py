from cv_bridge import CvBridge
import cv2 as cv

import torch
from .detection.detector import Detector

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import CompressedImage

from robot_interfaces.srv import MazeReadSign


class ReadSign(Node):
    def __init__(self, **kwargs):
        super(ReadSign, self).__init__('read_sign', **kwargs)

        # Detection Model
        self.declare_parameter(
            'segment_model_path',
            'wachakorn_maze_action/models/segment_model.pt',
        )

        self.declare_parameter(
            'classify_model_path',
            'wachakorn_maze_action/models/segment_model.pt',
        )

        self.segment_model_path = (
            self.get_parameter('segment_model_path')
            .get_parameter_value()
            .string_value
        )
        self.classify_model_path = (
            self.get_parameter('classify_model_path')
            .get_parameter_value()
            .string_value
        )

        self.device = torch.device('cpu')

        self.detector = Detector(
            self.segment_model_path, self.classify_model_path, self.device
        )

        self.detector.warmup_model()

        # Image Transform
        self.cv_bridge = CvBridge()
        self.input_image = None

        # Image Subscription
        image_qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=2,
        )

        self.image_subscription = self.create_subscription(
            CompressedImage,
            '/image_raw/compressed',
            self.set_image,
            image_qos_profile,
        )

        # Read Sign Service
        self.create_service(MazeReadSign, '/read_sign', self.read_sign)

    def set_image(self, image_message: CompressedImage):
        self.input_image = self.cv_bridge.compressed_imgmsg_to_cv2(
            image_message
        )

    def read_sign(
        self, request: MazeReadSign.Request, response: MazeReadSign.Response
    ):
        shots = request.shots  # noqa: F841
        # No used yet

        image = self.input_image
        image = cv.cvtColor(image, cv.COLOR_BGR2RGB)

        predicted_class = self.detector.detect(image)

        if predicted_class == 0:
            response.success = False
        elif predicted_class == 1:
            response.success = True
            response.facing_change = 1
        elif predicted_class == 2:
            response.success = True
            response.facing_change = -1
        elif predicted_class == 3:
            response.success = True
            response.facing_change = 2
        elif predicted_class == 4:
            response.success = True
            response.facing_change = 2
        elif predicted_class == 5:
            response.success = True
            response.stop_sign = True

        self.get_logger().info(f'Predicted class: {predicted_class}')

        return response


def main(args=None):
    rclpy.init(args=args)
    read_sign_node = ReadSign()

    # Spin Node
    rclpy.spin(read_sign_node)

    # Destroy node
    read_sign_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
