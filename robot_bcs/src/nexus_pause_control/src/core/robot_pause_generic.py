#!/usr/bin/env python
import rospy
import actionlib
from nexus_pause_control.msg import PauseFeedback, PauseResult, PauseAction, PauseGoal
from nexus_pause_control.srv import CheckPause, CheckPauseResponse, CheckPauseRequest

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import numpy as np
from std_msgs.msg import String

#TODO translate to C++

class PauseCaller:
	__instance = None
	@staticmethod
	def getInstance():
		""" Static access method. """
		if PauseCaller.__instance == None:
			PauseCaller()
		return PauseCaller.__instance

	def __init__(self):
		""" Virtually private constructor """
		if PauseCaller.__instance != None:
			raise Exception("{} is a singleton class".format(self.__class__))
		else:
			self.pause_action_client_ = actionlib.SimpleActionClient("pause_robot_action", PauseAction)
			self.pause_action_client_.wait_for_server(timeout=rospy.Duration(0.0))
			self.pause_requests = {}

			PauseCaller.__instance = self

	def add_pause_client(self, _id):
		if _id not in self.pause_requests.keys():
			self.pause_requests[_id] = False
			return True
		return False

	def remove_pause_client(self, _id):
		self.pause_requests.pop(_id, None)

	def set_pause_state(self, _id, val):
		self.pause_requests[_id] = val

	def pause_robot(self, pause):
		if PauseCaller.__instance == None:
			raise Exception("Cannot call singleton class {} method without initializing with getInstance".format(self.__class__.__name__))
		
		target = PauseGoal()
		target.pause = pause
		self.pause_action_client_.send_goal(target)
		self.pause_action_client_.wait_for_result()

class VelocityTracker:
	__instance = None

	@staticmethod
	def getInstance():
		""" Static access method. """
		if VelocityTracker.__instance == None:
			VelocityTracker()

		return VelocityTracker.__instance

	def __init__(self):
		if VelocityTracker.__instance != None:
			raise Exception("{} is a singleton class".format(self.__class__))
		else:
			self._initialized = False
			VelocityTracker.__instance = self

	def set_ros_comms(self):
		if self._initialized:
			return

		self.threshold = rospy.get_param("~threshold", 0.01)
		self.odom = None
		odom_sub = rospy.Subscriber("odom_topic", Odometry, self.odom_cb)

		self._initialized = True

	def checkOdomReceived(self):
		if self.odom is None:
			return False
		else:
			return True

	def odom_cb(self, msg):
		self.odom = msg
		speed = np.linalg.norm([self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z])

		if speed < self.threshold:
			self.paused_ = True
		else:
			self.paused_ = False

class PauseActionInterface:
	def __init__(self, _id):
		self._id = _id
		self._pause_caller = PauseCaller.getInstance()
		if self._pause_caller.add_pause_client(self._id):
			self._as = actionlib.SimpleActionServer("pause_robot_interface_"+str(self._id), PauseAction, execute_cb=self.action_cb, auto_start=False)
			#self._velocity_tracker = VelocityTracker.getInstance()
			#self._velocity_tracker.set_ros_comms()
		else:
			rospy.logerr("Attempted to add a pause client with an already existing ID!")

		self._as.start()
		
	def action_cb(self, goal):
		
		#if not self._velocity_tracker.checkOdomReceived():
		#	rospy.logerr("have not received odom in velocity tracker")
		#	self.set_action_result(False)
		#	return
		
		if goal.pause:
			
			print ("pause request ", self._id)
			self._pause_caller.set_pause_state(self._id, True)
			print ("values ", self._pause_caller.pause_requests)

			#if self._velocity_tracker.paused_:
			#	self.set_action_result(True)
			#else:
			print ("pausing generic")
			self._pause_caller.pause_robot(True)
			self.set_action_result(True)
			return

		else:

			print ("unpause request ", self._id)
			self._pause_caller.set_pause_state(self._id, False)
			print ("values ", self._pause_caller.pause_requests)

			if all(a == False for a in self._pause_caller.pause_requests.values()):
				print ("unpausing generic")
				self._pause_caller.pause_robot(False)
				self.set_action_result(False)
			else:
				self.set_action_result(True)
			
			'''
			if self._velocity_tracker.paused_:
				
				if all(a == False for a in self._pause_caller.pause_requests.values()):
					print ("unpausing generic")
					self._pause_caller.pause_robot(False)
					self.set_action_result(False)
				else:
					self.set_action_result(True)
	
			else:
				self.set_action_result(False)
			'''
			
			return
	
	def set_action_result(self, res):
		result = PauseResult()
		result.paused = res
		self._as.set_succeeded(result)

class PauseManager:
	def __init__(self):
		
		if not rospy.has_param("/nexus/pause_clients"):
			self.clients_ = []
		else:
			self.clients_ = rospy.get_param("/nexus/pause_clients")
		
		rospy.loginfo("Connecting clients {}".format(self.clients_))
		self.pause_interfaces = []

		for i in self.clients_:
			self.pause_interfaces.append(PauseActionInterface(i))

		rospy.loginfo("PauseManager Initialized".format(self.clients_))
		
def main():
	rospy.init_node("robot_pause_interface")
	ps = PauseManager()
	rospy.spin()
	
if __name__ == '__main__':
	main()