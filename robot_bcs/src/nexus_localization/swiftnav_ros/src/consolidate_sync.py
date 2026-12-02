#!/usr/bin/env python
import rospy
from nav_msgs.msg import Odometry
import tf
import tf.transformations as t
import message_filters
import numpy as np

class Consolidate(object):
	"""docstring for Consolidate"""
	def __init__(self):
		super(Consolidate, self).__init__()

		self.odom_broadcaster = tf.TransformBroadcaster()
		self.listener = tf.TransformListener() 

		self.odom_sub = message_filters.Subscriber("gps/rtkfix", Odometry)
		self.orient_sub = message_filters.Subscriber("gps/Orientation", Odometry)
		self.consolidated_pub = rospy.Publisher("odometry/gps", Odometry, queue_size=1)

		self.first_measurement = True

		self.listener.waitForTransform("base_footprint","gps", rospy.Time(),  rospy.Duration(30))
		self.gps_base_trans, self.gps_base_rot = self.listener.lookupTransform("gps","base_footprint", rospy.Time())
		
		self.ts = message_filters.ApproximateTimeSynchronizer([self.odom_sub, self.orient_sub], queue_size=3, slop=0.1,allow_headerless=True)
		self.ts.registerCallback(self.console)


	def console(self, odom, orient):

		consolidated = Odometry()

		position = (odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z)
		quat_orientation = (orient.pose.pose.orientation.x, orient.pose.pose.orientation.y, orient.pose.pose.orientation.z, orient.pose.pose.orientation.w)
		
		gps_to_base = t.concatenate_matrices(t.translation_matrix(self.gps_base_trans), t.quaternion_matrix(self.gps_base_rot))
		utm_to_gps = t.concatenate_matrices(t.translation_matrix(position), t.quaternion_matrix(quat_orientation))

		map_to_base = np.dot(utm_to_gps, gps_to_base)
		map_to_base_trans = t.translation_from_matrix(map_to_base)
		map_to_base_orient = t.quaternion_from_matrix(map_to_base)
		
		consolidated.header.stamp = odom.header.stamp
		consolidated.header.frame_id = "odom"
		consolidated.child_frame_id = "base_footprint"

		consolidated.pose.pose.position.x = map_to_base_trans[0]
		consolidated.pose.pose.position.y = map_to_base_trans[1]
		consolidated.pose.pose.position.z = map_to_base_trans[2]

		consolidated.pose.pose.orientation.x = map_to_base_orient[0]
		consolidated.pose.pose.orientation.y = map_to_base_orient[1]
		consolidated.pose.pose.orientation.z = map_to_base_orient[2]
		consolidated.pose.pose.orientation.w = map_to_base_orient[3]

		consolidated.pose.covariance[0] = odom.pose.covariance[0]
		consolidated.pose.covariance[7] = odom.pose.covariance[7]
		consolidated.pose.covariance[14] = odom.pose.covariance[14]
		consolidated.pose.covariance[21] = orient.pose.covariance[21]
		consolidated.pose.covariance[28] = orient.pose.covariance[28]
		consolidated.pose.covariance[35] = orient.pose.covariance[35]

		consolidated.twist.covariance[0] = odom.pose.covariance[0]*2
		consolidated.twist.covariance[7] = odom.pose.covariance[7]*2
		consolidated.twist.covariance[14] = odom.pose.covariance[14]*2
		consolidated.twist.covariance[21] = orient.pose.covariance[21]*2
		consolidated.twist.covariance[28] = orient.pose.covariance[28]*2
		consolidated.twist.covariance[35] = orient.pose.covariance[35]*2
		
		self.consolidated_pub.publish(consolidated)
		
def main():
	rospy.init_node('consolidate_sync')
	console = Consolidate()
	rospy.spin()

if __name__ == '__main__':
	main()
