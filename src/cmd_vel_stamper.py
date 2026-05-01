#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node


class CmdVelStamper(Node):
    def __init__(self) -> None:
        super().__init__('cmd_vel_stamper')
        self._publisher = self.create_publisher(TwistStamped, '/diff_drive_base_controller/cmd_vel', 10)
        self._subscription = self.create_subscription(Twist, '/cmd_vel', self._handle_cmd_vel, 10)

    def _handle_cmd_vel(self, msg: Twist) -> None:
        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.twist = msg
        self._publisher.publish(stamped)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelStamper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
