#!/usr/bin/python3

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self) -> None:
        super().__init__('odom_tf_broadcaster')
        self._broadcaster = TransformBroadcaster(self)
        self._subscription = self.create_subscription(Odometry, '/odom', self._handle_odom, 10)

    def _handle_odom(self, msg: Odometry) -> None:
        transform = TransformStamped()
        transform.header.frame_id = msg.header.frame_id or 'odom'
        transform.header.stamp = msg.header.stamp
        transform.child_frame_id = msg.child_frame_id or 'base_footprint'
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self._broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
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
