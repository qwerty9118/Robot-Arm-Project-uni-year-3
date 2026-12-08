#!/usr/bin/env python3

# Copyright 2016 Open Source Robotics Foundation, Inc.
# (License text omitted for brevity)

# import libraries
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from control_msgs.msg import JointJog
from sensor_msgs.msg import JointState
import math

import csv
import time
from datetime import datetime

class GoalMovementMover6(Node):
	def __init__(self):
		super().__init__('GoalMovementMover6')
		self.joint_states = [0.0] * 6
		self.known_states = False
		self.start_time = time.time()         	
		self.subscription_cb_group = MutuallyExclusiveCallbackGroup()
		self.timer_cb_group = MutuallyExclusiveCallbackGroup()
		self.publisher_ = self.create_publisher(JointJog,'/JointJog',10)
		self.state_subscription_ = self.create_subscription(JointState,'/joint_states',self.topic_jointStatesCallback,10,callback_group=self.subscription_cb_group)

		# Create a timer to run the main control loop
		self.timer_ = self.create_timer(4.0,self.timer_callback,callback_group=self.timer_cb_group)
		
	def topic_jointStatesCallback(self, msg):
		if len(msg.position) >= 6:
			self.joint_states = list(msg.position[:6])
			if not self.known_states:
				self.known_states = True
				self.get_logger().info('Received initial joint states.')
	
	def timer_callback(self):
		self.move_my_robot()
		
	# define send_msg publishes joint velocities to joint_jog, and records 
	# actual and command velocities
	def send_msg(self, vel):
		msg = JointJog()
		msg.joint_names = ["joint1"]
		msg.velocities = [vel]
		self.publisher_.publish(msg)
		
	# define move_my_robot which is called by the timer to move the mover6 arm
	def move_my_robot(self):
		if not self.known_states:
			self.get_logger().info("Waiting for joint states...", throttle_duration_sec=2)
			return
		else:
			while 1:
				joint1_demand=0.9
				error_val=(joint1_demand-self.joint_states[0])
				#self.get_logger().info("Current abs error: %f" % abs(error_val))
				if abs(error_val)>0.03:
					self.send_msg(0.25*(joint1_demand-self.joint_states[0])/abs(joint1_demand-self.joint_states[0]))
				if abs(error_val)<0.03:
					self.send_msg(0.0)
def main():
	rclpy.init()
	node = GoalMovementMover6()
	executor=MultiThreadedExecutor()
	executor.add_node(node)
	
	try:
		executor.spin()
	except KeyboardInterrupt:
		pass
	finally:
		# send a stop before shutting down
		node.send_msg(0.0)
		executor.shutdown()
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
    main()
