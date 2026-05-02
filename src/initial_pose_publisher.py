#!/usr/bin/python3

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class InitialPosePublisher(Node):
    def __init__(self) -> None:
        super().__init__('initial_pose_publisher')
        self.declare_parameter('initial_pose_x', 0.0)
        self.declare_parameter('initial_pose_y', 0.0)
        self.declare_parameter('initial_pose_yaw', 0.0)
        self.declare_parameter('publish_period', 0.5)
        self.declare_parameter('publish_attempts', 4)
        self.declare_parameter('stamp_offset_seconds', 0.1)

        self._initial_pose_x = float(self.get_parameter('initial_pose_x').value)
        self._initial_pose_y = float(self.get_parameter('initial_pose_y').value)
        self._initial_pose_yaw = float(self.get_parameter('initial_pose_yaw').value)
        self._attempts_remaining = int(self.get_parameter('publish_attempts').value)
        self._stamp_offset_seconds = float(self.get_parameter('stamp_offset_seconds').value)
        self._publish_attempts = self._attempts_remaining
        self._odom_ready = False
        self._has_logged_wait = False
        self._last_odom_stamp = None

        self._publisher = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self._subscription = self.create_subscription(Odometry, '/odom', self._handle_odom, 10)
        self._timer = self.create_timer(
            float(self.get_parameter('publish_period').value),
            self._publish_initial_pose,
        )

    def _handle_odom(self, msg: Odometry) -> None:
        self._odom_ready = True
        self._last_odom_stamp = msg.header.stamp

    def _publish_initial_pose(self) -> None:
        if self._attempts_remaining <= 0:
            self._timer.cancel()
            return

        if not self._odom_ready or self._last_odom_stamp is None:
            if not self._has_logged_wait:
                self.get_logger().info('Waiting for /odom before publishing the automatic AMCL initial pose.')
                self._has_logged_wait = True
            return

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self._offset_stamp(self._last_odom_stamp)
        msg.pose.pose.position.x = self._initial_pose_x
        msg.pose.pose.position.y = self._initial_pose_y
        msg.pose.pose.orientation.z = self._sin_half_yaw()
        msg.pose.pose.orientation.w = self._cos_half_yaw()
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.06853891909122467
        self._publisher.publish(msg)
        self._attempts_remaining -= 1

        if self._attempts_remaining == self._publish_attempts - 1:
            self.get_logger().info(
                f'Publishing automatic AMCL initial pose near '
                f'({self._initial_pose_x:.2f}, {self._initial_pose_y:.2f}, {self._initial_pose_yaw:.2f}).'
            )

    def _sin_half_yaw(self) -> float:
        from math import sin
        return sin(self._initial_pose_yaw * 0.5)

    def _cos_half_yaw(self) -> float:
        from math import cos
        return cos(self._initial_pose_yaw * 0.5)

    def _offset_stamp(self, stamp: Time) -> Time:
        total_nanoseconds = (stamp.sec * 1_000_000_000) + stamp.nanosec
        offset_nanoseconds = int(self._stamp_offset_seconds * 1_000_000_000)
        adjusted_nanoseconds = max(total_nanoseconds - offset_nanoseconds, 0)
        adjusted = Time()
        adjusted.sec = adjusted_nanoseconds // 1_000_000_000
        adjusted.nanosec = adjusted_nanoseconds % 1_000_000_000
        return adjusted


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
