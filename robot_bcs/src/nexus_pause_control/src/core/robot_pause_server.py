#!/usr/bin/env python
import rospy
import actionlib
from nexus_pause_control.msg import PauseFeedback, PauseResult, PauseAction
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import numpy as np
from nexus_waypoint_follow.srv import pause, pauseRequest
from std_msgs.msg import UInt16

class PauseServer:

	def __init__(self):
		
		self.odom = None

		sub = rospy.Subscriber("odom_topic", Odometry, self.odom_cb)

		self.threshold = rospy.get_param("threshold", 0.01)

		self.publisher = rospy.Publisher("velocity_topic", Twist, queue_size=1)
		
		self.hold_pause = False

		self._as = actionlib.SimpleActionServer("pause_robot_action", 
											PauseAction, 
											execute_cb=self.action_cb, 
											auto_start=False)
		rospy.loginfo("Pause robot action initialized")
		self._as.start()

	def odom_cb(self, msg):
		self.odom = msg

	def action_cb(self, goal):

		if self.odom is None:
			rospy.logerr("[PauseServer]: Have not received odom")
			
		if goal.pause:

			print ("pausing at server")

			if (self.odom is not None): 
				speed = np.linalg.norm([self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z])
				while speed > self.threshold:
					self.publisher.publish(Twist())
					speed = np.linalg.norm([self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z])

			print ("paused at server")
			#self.pause_publisher.publish(1)

			self.hold_pause = True
			self.set_action_result()
			return
		else:
			print ("unpausing on server")
			#self.pause_publisher.publish(0)
			self.hold_pause = False
			self.set_action_result()
			return

	def set_action_result(self):
		self._as.set_succeeded(PauseResult())

	def control(self):
		if self.hold_pause:
			#print ("paused on server")
			self.publisher.publish(Twist())

def main():
	rospy.init_node("robot_pause_server")
	
	ps = PauseServer()
	rate = rospy.Rate(15)
	while not rospy.is_shutdown():
		ps.control()
		rate.sleep()

if __name__ == '__main__':
	main()