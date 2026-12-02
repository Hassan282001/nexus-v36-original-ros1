#!/usr/bin/env python
import rospy
from nav_msgs.msg import Odometry
import tf
import tf.transformations as t
import numpy as np

class DummyLocalizationPublisher:

    def __init__(self):
        
        self.odom_publisher = rospy.Publisher("odometry/filtered", Odometry, queue_size=1)
        self.odom_broadcaster = tf.TransformBroadcaster()

    def process(self):
        map_to_base_trans = [0.0, 0.0, 0.0]
        map_to_base_orient = [0.0, 0.0, 0.0, 1.0]
        stamp = rospy.Time.now()

        consolidated = Odometry()

        consolidated.header.stamp = stamp	
        consolidated.header.frame_id = "odom"
        consolidated.child_frame_id = "base_footprint"

        consolidated.pose.pose.position.x = map_to_base_trans[0]
        consolidated.pose.pose.position.y = map_to_base_trans[1]
        consolidated.pose.pose.position.z = map_to_base_trans[2]
            
        consolidated.pose.pose.orientation.x = map_to_base_orient[0]
        consolidated.pose.pose.orientation.y = map_to_base_orient[1]
        consolidated.pose.pose.orientation.z = map_to_base_orient[2]
        consolidated.pose.pose.orientation.w = map_to_base_orient[3]
        
        self.odom_broadcaster.sendTransform(
                map_to_base_trans,
                map_to_base_orient,
                stamp,
                "base_footprint",
                "odom"
                )

        self.odom_publisher.publish(consolidated)
        
def main():
    rospy.init_node('dummy_localization_publisher')
    dlp = DummyLocalizationPublisher()
    rate = rospy.Rate(25)
    while not rospy.is_shutdown():
        dlp.process()
        rate.sleep()
	
if __name__ == '__main__':
	main()
