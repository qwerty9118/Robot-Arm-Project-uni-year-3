#!/usr/bin/env python3
"""
basic_movement.py

Every 16 seconds, loops through 4secs a thing:
    velocity 0.5
    stop
    velocity -0.5
    stop
    repeat

Ctrl+C to stop.
"""

import rclpy
from rclpy.node import Node
from control_msgs.msg import JointJog


class BasicMovement(Node):
    def __init__(self):
        super().__init__('BasicMovement')
        self.publisher = self.create_publisher(JointJog, '/JointJog', 10)
        self.timer = self.create_timer(4.0, self.timer_callback)  # 4000ms
        self.state = 0

    def send_msg(self, vel):
        msg = JointJog()
        msg.joint_names = ["joint1"]
        msg.velocities = [vel]
        self.publisher.publish(msg)

    def timer_callback(self):
        if self.state == 0:
            self.send_msg(0.5)
            self.state = 1
        elif self.state == 1:
            self.send_msg(0.0)
            self.state = 2
        elif self.state == 2:
            self.send_msg(-0.5)
            self.state = 3
        elif self.state == 3:
            self.send_msg(0.0)
            self.state = 0

def main():
    rclpy.init()
    node = BasicMovement()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # send a stop before shutting down
        node.send_msg(0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
