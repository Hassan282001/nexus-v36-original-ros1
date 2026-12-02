#!/usr/bin/env python
import rospy
from nav_msgs.msg import Odometry

def main():
    rospy.init_node("fake_odom_publisher")
    pub = rospy.Publisher("/nexus/odometry/filtered", Odometry, 1)

    while not rospy.is_shutdown():
        msg = Odometry()
        msg.header.stamp = rospy.Time.now()
        msg.twist.twist.linear.x = 0.05
        pub.publish(msg)

if __name__ == "__main__":
    main()