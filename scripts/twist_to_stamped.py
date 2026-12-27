#!/usr/bin/env python3
"""
Relay unstamped geometry_msgs/msg/Twist (/cmd_vel_unstamped)
to stamped geometry_msgs/msg/TwistStamped (/cmd_vel) for ROS 2 Jazzy
diff_drive_controller compatibility with legacy teleop/gesture nodes.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped


class TwistToStamped(Node):
    def __init__(self):
        super().__init__('twist_to_stamped')
        self.declare_parameter('frame_id', 'base_footprint')
        self.frame_id = self.get_parameter('frame_id').value

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.sub = self.create_subscription(
            Twist,
            '/cmd_vel_unstamped',
            self._on_twist,
            10,
        )
        self.get_logger().info(
            'Relaying /cmd_vel_unstamped (Twist) -> /cmd_vel (TwistStamped)'
        )

    def _on_twist(self, msg: Twist):
        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = self.frame_id
        stamped.twist = msg
        self.pub.publish(stamped)


def main():
    rclpy.init()
    node = TwistToStamped()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
