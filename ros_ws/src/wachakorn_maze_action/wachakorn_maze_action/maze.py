import math
from numbers import Number
from enum import Enum
from dataclasses import dataclass
from typing import List, Tuple, Optional

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node, MutuallyExclusiveCallbackGroup
from rclpy.action import (
    ActionServer,
    ActionClient,
    GoalResponse,
    CancelResponse,
)
from rclpy.action.server import ServerGoalHandle

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose

from robot_interfaces.action import MazeForward, MazeRotate

from wachakorn_chase_object.clamped_proportional_controller import (
    ClampedProportionalController,
)
from wachakorn_chase_object.ros_utils import (
    rotation_to_quat_message,
    quat_message_to_rotation,
)


class Facing(Enum):
    X_POSITIVE = 0
    Y_POSITIVE = 1
    X_NEGATIVE = 2
    Y_NEGATIVE = 3


def signed_angle_difference(vector_a, vector_b):
    """Vector b is target vector."""
    x = np.sum(np.multiply(vector_a, vector_b))
    y = np.cross(vector_a, vector_b)
    return np.arctan2(y, x)


@dataclass
class RobotPose:
    x: int
    y: int
    facing: Facing

    def get_facing_angle_radians(self):
        return self.facing.value * math.pi / 2

    def get_facing_vector(self):
        theta = self.get_facing_angle_radians()

        return np.array([math.cos(theta), math.sin(theta)])

    def rotate_clockwise(self):
        self.facing = Facing((self.facing.value - 1) % len(Facing))

    def rotate_counterlockwise(self):
        self.facing = Facing((self.facing.value + 1) % len(Facing))


class Maze:
    def __init__(
        self,
        maze_width,
        maze_height,
        edges: Optional[List],
        agent_starting_pose: Optional[RobotPose],
        maze_scale: Number = 1,
        x_offset=0,
        y_offset=0,
    ):
        self.nodes = [
            (i, j) for i in range(maze_width) for j in range(maze_height)
        ]
        self.V = len(self.nodes)
        self.nodes_set = set(self.nodes)

        if edges is not None:
            self.edges_forward = set(edges)
            self.E = len(self.edges_uni)

            self.edges_reverse = set((a, b) for b, a in self.edges_uni)

            self.edges_all = set()
            self.edges_all.update(self.edges_forward)
            self.edges_all.update(self.edges_reverse)
        else:
            self.edges_forward = None
            self.E = self.V * (self.V - 1) // 2
            self.edges_reverse = None
            self.edges_all = None

        if agent_starting_pose is not None:
            self.set_agent_pose(agent_starting_pose)
        else:
            self.set_agent_pose(RobotPose(0, 0, 0))

        self.maze_scale = maze_scale
        self.maze_x_offset = x_offset
        self.maze_y_offset = y_offset

    def set_agent_pose(self, agent_pose: RobotPose):
        if (agent_pose.x, agent_pose.y) not in self.nodes_set:
            raise ValueError(f'Pose {agent_pose=} not in maze')
        self.agent_pose = agent_pose

    def get_agent_pose(self):
        return self.agent_pose

    def get_real_pose(self, agent_pose: RobotPose) -> Tuple[Tuple, np.ndarray]:
        return (
            agent_pose.x * self.maze_scale + self.maze_y_offset,
            agent_pose.y * self.maze_scale + self.maze_y_offset,
        ), agent_pose.get_facing_vector()

    def rotate_clockwise(self):
        self.agent_pose.rotate_clockwise()

    def rotate_counterclockwise(self):
        self.agent_pose.rotate_counterlockwise()

    def get_forward_pose(self):
        # Get pose if were to move forward, no collision checks
        next_robot_x = self.agent_pose.x
        next_robot_y = self.agent_pose.y

        current_robot_facing = self.agent_pose.facing

        if current_robot_facing == Facing.X_POSITIVE:
            next_robot_x += 1
        elif current_robot_facing == Facing.Y_POSITIVE:
            next_robot_y += 1
        elif current_robot_facing == Facing.X_NEGATIVE:
            next_robot_x -= 1
        elif current_robot_facing == Facing.Y_NEGATIVE:
            next_robot_y -= 1
        else:
            raise ValueError(f'Invalid facing value {current_robot_facing}')

        next_pose = (next_robot_x, next_robot_y)

        return next_pose

    def can_move_forward(self):
        current_robot_x = self.agent_pose.x
        current_robot_y = self.agent_pose.y

        current_pose = (current_robot_x, current_robot_y)
        next_pose = self.get_forward_pose()
        in_map = next_pose in self.nodes_set

        if self.edges_all is None:
            return in_map

        return in_map and (current_pose, next_pose) in self.edges_all


class MazeNode(Node):
    def __init__(self, **kwargs):
        super(MazeNode, self).__init__('maze_node', **kwargs)

        # Maze Parameters
        self.maze_width = 6
        self.maze_height = 5

        # self.maze_scale = 0.85
        self.maze_scale = 0.87
        self.maze_x_offset = -0.05
        self.maze_y_offset = 0.0

        # robot_initial_pose = RobotPose(0, 0, Facing(0))
        # robot_initial_pose = RobotPose(4, 2, Facing(3))
        # robot_initial_pose = RobotPose(4, 0, Facing(1))
        # robot_initial_pose = RobotPose(1, 1, Facing(3))
        # robot_initial_pose = RobotPose(3, 0, Facing(1))
        robot_initial_pose = RobotPose(5, 0, Facing(3))

        self.maze = Maze(
            self.maze_width,
            self.maze_height,
            edges=None,
            agent_starting_pose=robot_initial_pose,
            maze_scale=self.maze_scale,
            x_offset=self.maze_x_offset,
            y_offset=self.maze_y_offset,
        )

        self.get_logger().info(
            f'Initializing maze: Initial location - {self.maze.get_agent_pose()}'
        )

        # Rotate Match parameters
        self.angle_radians_deadzone = 3 * math.pi / 180

        # Pose Subscriber
        pose_subscriber_callback_group = MutuallyExclusiveCallbackGroup()
        self.pose_subscriber = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.set_pose,
            10,
            callback_group=pose_subscriber_callback_group,
        )

        # cmd_vel publisher
        cmd_vel_publisher_callback_group = MutuallyExclusiveCallbackGroup()
        self.command_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10,
            callback_group=cmd_vel_publisher_callback_group,
        )

        # Transform
        self.transform_buffer = Buffer()
        self.transform_listener = TransformListener(
            self.transform_buffer, self, spin_thread=True
        )

        # Nav2 action client
        nav2_action_client_callback_group = MutuallyExclusiveCallbackGroup()
        self.nav2_action_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
            callback_group=nav2_action_client_callback_group,
        )

        # Move Forward Server
        self.running = False

        move_forward_server_callback_group = MutuallyExclusiveCallbackGroup()
        self.move_forward_server = ActionServer(
            self,
            MazeForward,
            'maze_forward',
            execute_callback=self.move_forward_execute,
            goal_callback=self.move_forward_goal_callback,
            cancel_callback=self.move_forward_cancel_callback,
            callback_group=move_forward_server_callback_group,
        )

        # Rotate Server
        rotate_server_callback_group = MutuallyExclusiveCallbackGroup()
        self.rotate_server = ActionServer(
            self,
            MazeRotate,
            'maze_rotate',
            execute_callback=self.rotate_execute,
            goal_callback=self.rotate_goal_callback,
            cancel_callback=self.rotate_cancel_callback,
            callback_group=rotate_server_callback_group,
        )

        self.pose = None

    def set_pose(self, pose_message: PoseWithCovarianceStamped):
        self.pose = pose_message.pose.pose

    def move_forward_execute(self, goal_handle: ServerGoalHandle):
        self.get_logger().info('Executing move foward')

        self.running = True

        move_forward_goal: MazeForward.Goal = goal_handle.request  # noqa: F841
        move_forward_result: MazeForward.Result = MazeForward.Result()

        can_move_forward = self.maze.can_move_forward()

        self.get_logger().info(
            f'[{self.maze.get_agent_pose()=}] Can move forward: {can_move_forward}'
        )
        if not can_move_forward:
            self.running = False
            move_forward_result.success = False
            goal_handle.abort()
            return move_forward_result

        # Moving forward
        next_pose = self.maze.get_forward_pose()
        next_facing = self.maze.agent_pose.facing
        next_agent_pose = RobotPose(*next_pose, next_facing)
        real_next_pose, forward_vector = self.maze.get_real_pose(
            next_agent_pose
        )

        facing_angle_radians = self.maze.agent_pose.get_facing_angle_radians()

        # Form Nav2 message
        sleep_rate = self.create_rate(5)

        target_pose = PoseStamped()
        target_pose.header.frame_id = 'map'
        target_pose.header.stamp = self.get_clock().now().to_msg()
        target_pose.pose.position.x = real_next_pose[0]
        target_pose.pose.position.y = real_next_pose[1]
        target_pose.pose.orientation = rotation_to_quat_message(
            Rotation.from_euler('z', facing_angle_radians)
        )

        self.get_logger().info(
            f'[{self.maze.get_agent_pose()=}] Sending Goal: {target_pose}'
        )

        nav_goal_msg = NavigateToPose.Goal()
        nav_goal_msg.pose = target_pose

        self.nav2_action_client.wait_for_server()

        nav_send_goal_future = self.nav2_action_client.send_goal_async(
            nav_goal_msg
        )

        self.get_logger().info('Nav goal sent')

        # i = 0
        while not nav_send_goal_future.done() and self.running:
            sleep_rate.sleep()
            # if i % 10 == 0:
            #     self.get_logger().info('Waiting for goal future')
            # i += 1

        if not self.running:
            self.running = False
            move_forward_result.success = False
            goal_handle.abort()
            return move_forward_result

        # self.get_logger().info('Nav goal sent')

        nav_goal_handle = nav_send_goal_future.result()
        nav_result_future = nav_goal_handle.get_result_async()
        i = 0  # noqa: F841
        while not nav_result_future.done() and self.running:
            sleep_rate.sleep()
            # if i % 10 == 0:
            #     self.get_logger().info('Waiting for result')
            # i += 1

        if not self.running:
            self.running = False
            move_forward_result.success = False
            goal_handle.abort()
            return move_forward_result

        self.get_logger().info('Reached Nav2 point')

        # Moved Forward

        # Update Maze
        self.maze.set_agent_pose(next_agent_pose)

        # Rotate to match
        self.get_logger().info('Rotating to match')
        self.rotate_to_match(forward_vector)

        self.running = False
        move_forward_result.success = True
        goal_handle.succeed()
        return move_forward_result

    def move_forward_goal_callback(self, goal_request):
        """Accept or reject a client request to begin an action."""
        self.get_logger().info('Received goal request')

        if self.running:
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def move_forward_cancel_callback(self, cancel_request):
        """Accept or reject a client request to cancel an action."""
        self.get_logger().info('Received cancel request')

        if not self.running:
            return CancelResponse.REJECT

        # Stop planning
        self.running = False

        return CancelResponse.ACCEPT

    def get_robot_transform(self):
        target_frame_id = 'map'
        robot_frame_id = 'base_footprint'

        # Wait for current
        robot_transform = None
        try:
            robot_transform = self.transform_buffer.lookup_transform(
                target_frame_id,
                robot_frame_id,
                self.get_clock().now().to_msg(),
                # self.scan_timestamp.to_msg(),
                # (self.scan_timestamp - rclpy.duration.Duration(nanoseconds=50000000)).to_msg(),
                # timeout=rclpy.duration.Duration(nanoseconds=25000000)
                timeout=rclpy.duration.Duration(nanoseconds=150000000),
            )
        except TransformException as ex:
            self.get_logger().info(
                f"[Get Current Position] Could not transform '{robot_frame_id}' to '{target_frame_id}': {ex}"
            )

        return robot_transform

    def rotate_to_match(self, target_heading: np.ndarray):
        sleep_rate = self.create_rate(20)

        robot_transform = self.get_robot_transform()
        while robot_transform is None:
            sleep_rate.sleep()
            robot_transform = self.get_robot_transform()

        def calculate_error(orientation):
            current_rotation = quat_message_to_rotation(orientation)
            current_angle_radians = current_rotation.as_euler('xyz')[2]
            current_heading = np.array(
                [
                    math.cos(current_angle_radians),
                    math.sin(current_angle_radians),
                ]
            )

            return signed_angle_difference(current_heading, target_heading)

        error_theta_radians = calculate_error(
            robot_transform.transform.rotation
        )

        kp = 1 / 5
        BURGER_MAX_ANGULAR_RATE_RADIANS = 2.84  # rad/s

        CONTROLLER_COMMAND_MIN = BURGER_MAX_ANGULAR_RATE_RADIANS * 0.05
        # CONTROLLER_COMMAND_MAX = BURGER_MAX_ANGULAR_RATE_RADIANS * 0.8
        CONTROLLER_COMMAND_MAX = BURGER_MAX_ANGULAR_RATE_RADIANS * 0.4

        controller = ClampedProportionalController(
            kp=kp,
            command_min=CONTROLLER_COMMAND_MIN,
            command_max=CONTROLLER_COMMAND_MAX,
        )

        self.get_logger().info(f'Initial Error: {error_theta_radians} radians')

        previous_time = self.get_clock().now()
        while (
            abs(error_theta_radians) > self.angle_radians_deadzone
            and self.running
        ):
            # Rotate
            current_time = self.get_clock().now()
            twist_command = Twist()
            twist_command.angular.z = controller.execute(
                error_theta_radians, current_time, previous_time
            )

            self.command_publisher.publish(twist_command)

            previous_time = current_time

            new_robot_transform = self.get_robot_transform()
            robot_transform = (
                new_robot_transform
                if new_robot_transform is not None
                else robot_transform
            )

            error_theta_radians = calculate_error(
                robot_transform.transform.rotation
            )
            sleep_rate.sleep()

        # Stop Robot
        twist_command = Twist()
        self.command_publisher.publish(twist_command)

    def rotate_goal_callback(self, goal_request):
        """Accept or reject a client request to begin an action."""
        self.get_logger().info('Received goal request')

        if self.running:
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def rotate_cancel_callback(self, cancel_request):
        """Accept or reject a client request to cancel an action."""
        self.get_logger().info('Received cancel request')

        if not self.running:
            return CancelResponse.REJECT

        # Stop planning
        self.running = False

        return CancelResponse.ACCEPT

    def rotate_execute(self, goal_handle: ServerGoalHandle):
        self.get_logger().info('Executing move foward')

        self.running = True

        rotate_goal: MazeRotate.Goal = goal_handle.request
        rotate_result: MazeRotate.Result = MazeRotate.Result()

        facing_change = rotate_goal.facing_change

        current_pose = self.maze.get_agent_pose()
        next_pose = RobotPose(
            current_pose.x, current_pose.y, current_pose.facing
        )

        for i in range(abs(facing_change)):
            if facing_change < 0:
                next_pose.rotate_clockwise()
            else:
                next_pose.rotate_counterlockwise()

        self.get_logger().info(f'[{current_pose=}] Next Pose: {next_pose=}')
        new_heading = next_pose.get_facing_vector()

        self.get_logger().info('Rotating')
        self.rotate_to_match(new_heading)

        self.get_logger().info('Done Rotating')
        self.maze.set_agent_pose(next_pose)

        self.running = False

        rotate_result.success = True
        goal_handle.succeed()
        return rotate_result


def main(args=None):
    rclpy.init(args=args)

    executor = MultiThreadedExecutor()

    maze_node = MazeNode()

    executor.add_node(maze_node)

    # Spin Node
    # rclpy.spin(maze_node)
    executor.spin()

    # Destroy node
    maze_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
