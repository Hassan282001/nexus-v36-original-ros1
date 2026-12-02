#!/usr/bin/env python
import rospy
from sensor_msgs.msg import JointState
import message_filters
from std_msgs.msg import Float64

class JointStatePublisher():

	def __init__(self):

		self.exclusion_param = rospy.get_param('~exclusion_list', [])

		self.queue_size = rospy.get_param("~queue_size", 10)
		self.slop = rospy.get_param("~slop", 0.25)

		self.js_pub = rospy.Publisher("joint_states", JointState, queue_size=1)
		
		fr_v = True
		fl_v = True
		bl_v = True
		br_v = True
		
		for i in self.exclusion_param:
			if i == 1:
				fr_v = False
			if i == 2:
				fl_v = False
			if i == 3:
				bl_v = False
			if i == 4:
				br_v = False
					
	
		fr_v_sub = message_filters.Subscriber("fr_v/feedback", Float64)
		fl_v_sub = message_filters.Subscriber("fl_v/feedback", Float64)
		bl_v_sub = message_filters.Subscriber("bl_v/feedback", Float64)
		br_v_sub = message_filters.Subscriber("br_v/feedback", Float64)

		fr_r_sub = message_filters.Subscriber("fr_r/feedback", Float64)
		fl_r_sub = message_filters.Subscriber("fl_r/feedback", Float64)
		bl_r_sub = message_filters.Subscriber("bl_r/feedback", Float64)
		br_r_sub = message_filters.Subscriber("br_r/feedback", Float64)
		
		if fr_v and fl_v and bl_v and br_v:
			self.ts = message_filters.ApproximateTimeSynchronizer([fr_v_sub, fl_v_sub, bl_v_sub, br_v_sub, fr_r_sub, fl_r_sub, bl_r_sub, br_r_sub], self.queue_size, self.slop, allow_headerless=True)
			self.ts.registerCallback(self.sync_all_cb)

		elif not fr_v and fl_v and bl_v and br_v:
			self.ts = message_filters.ApproximateTimeSynchronizer([fl_v_sub, bl_v_sub, br_v_sub, fr_r_sub, fl_r_sub, bl_r_sub, br_r_sub], self.queue_size, self.slop, allow_headerless=True)
			self.ts.registerCallback(self.sync_frex_cb)

		elif fr_v and not fl_v and bl_v and br_v:
			self.ts = message_filters.ApproximateTimeSynchronizer([fr_v_sub, bl_v_sub, br_v_sub, fr_r_sub, fl_r_sub, bl_r_sub, br_r_sub], self.queue_size, self.slop, allow_headerless=True)
			self.ts.registerCallback(self.sync_flex_cb)

		elif fr_v and fl_v and not bl_v and br_v:
			self.ts = message_filters.ApproximateTimeSynchronizer([fr_v_sub, fl_v_sub, br_v_sub, fr_r_sub, fl_r_sub, bl_r_sub, br_r_sub], self.queue_size, self.slop, allow_headerless=True)
			self.ts.registerCallback(self.sync_blex_cb)

		elif fr_v and fl_v and bl_v and not br_v:
			self.ts = message_filters.ApproximateTimeSynchronizer([fr_v_sub, fl_v_sub, bl_v_sub, fr_r_sub, fl_r_sub, bl_r_sub, br_r_sub], self.queue_size, self.slop, allow_headerless=True)
			self.ts.registerCallback(self.sync_brex_cb)

	def sync_all_cb(self, fr_v, fl_v, bl_v, br_v, fr_r, fl_r, bl_r, br_r):
		js = JointState()
		js.header.stamp = rospy.Time.now()
		js.name = ["fr_v", "fl_v", "bl_v", "br_v", "fr_r", "fl_r", "bl_r", "br_r"]
		js.position = [0, 0, 0, 0, fr_r.data, fl_r.data, bl_r.data, br_r.data]
		js.velocity = [fr_v.data, fl_v.data, bl_v.data, br_v.data, 0, 0, 0, 0]
		self.js_pub.publish(js)

	def sync_frex_cb(self, fl_v, bl_v, br_v, fr_r, fl_r, bl_r, br_r):
		js = JointState()
		js.header.stamp = rospy.Time.now()
		js.name = ["fl_v", "bl_v", "br_v", "fr_r", "fl_r", "bl_r", "br_r"]
		js.position = [0, 0, 0, fr_r.data, fl_r.data, bl_r.data, br_r.data]
		js.velocity = [fl_v.data, bl_v.data, br_v.data, 0, 0, 0, 0]
		self.js_pub.publish(js)

	def sync_flex_cb(self, fr_v, bl_v, br_v, fr_r, fl_r, bl_r, br_r):
		js = JointState()
		js.header.stamp = rospy.Time.now()
		js.name = ["fr_v", "bl_v", "br_v", "fr_r", "fl_r", "bl_r", "br_r"]
		js.position = [0, 0, 0, fr_r.data, fl_r.data, bl_r.data, br_r.data]
		js.velocity = [fr_v.data, bl_v.data, br_v.data, 0, 0, 0, 0]
		self.js_pub.publish(js)

	def sync_blex_cb(self, fr_v, fl_v, br_v, fr_r, fl_r, bl_r, br_r):
		js = JointState()
		js.header.stamp = rospy.Time.now()
		js.name = ["fr_v", "fl_v", "br_v", "fr_r", "fl_r", "bl_r", "br_r"]
		js.position = [0, 0, 0, fr_r.data, fl_r.data, bl_r.data, br_r.data]
		js.velocity = [fr_v.data, fl_v.data, br_v.data, 0, 0, 0, 0]
		self.js_pub.publish(js)

	def sync_brex_cb(self, fr_v, fl_v, bl_v, fr_r, fl_r, bl_r, br_r):
		js = JointState()
		js.header.stamp = rospy.Time.now()
		js.name = ["fr_v", "fl_v", "bl_v", "fr_r", "fl_r", "bl_r", "br_r"]
		js.position = [0, 0, 0, fr_r.data, fl_r.data, bl_r.data, br_r.data]
		js.velocity = [fr_v.data, fl_v.data, bl_v.data, 0, 0, 0, 0]
		self.js_pub.publish(js)

def main():

	rospy.init_node('nexus_joint_state_publisher')
	cl = JointStatePublisher()
	rospy.spin()

if __name__ == '__main__':
	main()
