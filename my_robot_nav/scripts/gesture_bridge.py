#!/usr/bin/env python3
"""
ROS 2 Jazzy Hand Gesture Bridge (stdin pipe mode)
Modes (parameter 'mode'):
  - 'drive' (default): publishes geometry_msgs/msg/TwistStamped to /cmd_vel
    F=Forward, B=Backward, L=Left, R=Right, S/N=Stop, Q=Quit (0.7s watchdog)
  - 'nav2': sends nav2_msgs/action/NavigateToPose goals on /navigate_to_pose
    L (1 finger)  -> Zone A (-4.0,  0.5)
    R (2 fingers) -> Zone B ( 5.2,  0.0)
    B (3 fingers) -> Zone C ( 4.5, -4.0)
    F (4 fingers) -> Home   ( 0.0,  0.0)
    S (0 fingers) -> Cancel active goal
    N (no hand)   -> Keep navigating
"""
import math
import select
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose

WATCHDOG_SEC = 0.7

CMD_MAP = {
    'F': (0.6, 0.0, 'FORWARD'),
    'B': (-0.4, 0.0, 'BACKWARD'),
    'L': (0.0, 1.0, 'LEFT'),
    'R': (0.0, -1.0, 'RIGHT'),
    'S': (0.0, 0.0, 'STOP'),
    'N': (0.0, 0.0, 'STOP'),
}

# Safe open-space waypoints inside worlds/my_robot_room.sdf (x, y, yaw_rad, label)
NAV2_GOALS = {
    'L': (-4.0, 0.5, 1.57, 'Zone A (NW)'),
    'R': (5.2, 0.0, 0.0, 'Zone B (East)'),
    'B': (4.5, -4.0, 0.0, 'Zone C (SE)'),
    'F': (0.0, 0.0, 0.0, 'Home (0,0)'),
}


class GestureBridge(Node):
    def __init__(self):
        super().__init__('gesture_bridge')
        self.declare_parameter('mode', 'drive')
        self.declare_parameter('frame_id', 'base_footprint')
        self.declare_parameter('map_frame', 'map')

        self.mode = str(self.get_parameter('mode').value).lower()
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.map_frame = str(self.get_parameter('map_frame').value)

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.nav_client = None
        self.active_goal_handle = None
        self.last_nav_cmd = None
        self.goal_hold_cmd = None
        self.goal_hold_since = 0.0

        self.current_cmd = 'S'
        self.last_rx_time = time.monotonic()

        if self.mode == 'nav2':
            self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.get_logger().info(
                'READY [NAV2 mode]: 1=ZoneA, 2=ZoneB, 3=ZoneC, 4=Home, Fist=Cancel'
            )
        else:
            self.mode = 'drive'
            self.get_logger().info(
                'READY [DRIVE mode]: Publishing TwistStamped -> /cmd_vel'
            )

    def publish_twist(self, lin: float, ang: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.pub.publish(msg)

    def send_nav_goal(self, cmd: str):
        x, y, yaw, label = NAV2_GOALS[cmd]
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('navigate_to_pose action server not available yet!')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = self.map_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(f'Gesture [{cmd}] -> Nav2 Goal: {label} ({x}, {y})')
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 goal rejected.')
            return
        self.active_goal_handle = goal_handle
        self.get_logger().info('Nav2 goal accepted.')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future):
        status = future.result().status
        self.get_logger().info(f'Nav2 goal finished (status={status}).')
        self.active_goal_handle = None

    def cancel_nav_goal(self):
        if self.active_goal_handle is not None:
            self.get_logger().info('Gesture [S/Fist] -> Canceling active Nav2 goal')
            self.active_goal_handle.cancel_goal_async()
            self.active_goal_handle = None
        else:
            self.publish_twist(0.0, 0.0)

    def handle_command(self, cmd: str, now: float):
        if self.mode == 'drive':
            if cmd in CMD_MAP:
                self.last_rx_time = now
                if cmd != self.current_cmd:
                    self.current_cmd = cmd
                    lin, ang, label = CMD_MAP[cmd]
                    print(
                        f'Gesture [{cmd}] -> {label:8s} (lin={lin:+.2f}, ang={ang:+.2f})',
                        flush=True,
                    )
            return

        # Nav2 mode: ignore 'N' (no hand) so robot keeps navigating
        if cmd == 'N':
            self.goal_hold_cmd = None
            return

        if cmd != self.goal_hold_cmd:
            self.goal_hold_cmd = cmd
            self.goal_hold_since = now
            return

        # Require holding gesture for 0.6s to avoid accidental triggers
        if (now - self.goal_hold_since) < 0.6:
            return

        if cmd == self.last_nav_cmd:
            return

        self.last_nav_cmd = cmd
        if cmd == 'S':
            self.cancel_nav_goal()
        elif cmd in NAV2_GOALS:
            self.send_nav_goal(cmd)


def main():
    rclpy.init()
    node = GestureBridge()

    try:
        while rclpy.ok():
            got_eof = False
            while True:
                readable, _, _ = select.select([sys.stdin], [], [], 0.0)
                if not readable:
                    break
                line = sys.stdin.readline()
                if not line:
                    got_eof = True
                    break
                cmd = line.strip().upper()[:1]
                if cmd == 'Q':
                    got_eof = True
                    break
                node.handle_command(cmd, time.monotonic())

            if got_eof:
                break

            now = time.monotonic()
            if node.mode == 'drive':
                if node.current_cmd not in ('S', 'N') and (now - node.last_rx_time) > WATCHDOG_SEC:
                    node.current_cmd = 'S'
                    print('[WATCHDOG] Signal timeout -> STOP', flush=True)
                lin, ang, _ = CMD_MAP[node.current_cmd]
                node.publish_twist(lin, ang)

            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if node.mode == 'drive':
            for _ in range(5):
                node.publish_twist(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()
        print('Gesture bridge stopped cleanly.', flush=True)


if __name__ == '__main__':
    main()
