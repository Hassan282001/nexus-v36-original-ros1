#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Imu
import tf
from geometry_msgs.msg import Twist, TwistWithCovarianceStamped, TwistStamped
import numpy as np

   
class NED_to_ENU():
    def __init__(self):
        self.imu_publisher = rospy.Publisher("/mavros/imu/data/enu", Imu, queue_size=1)
        self.twist_publisher = rospy.Publisher("/mavros/twist_body", TwistWithCovarianceStamped, queue_size=1)
        rospy.Subscriber("imu_topic", Imu, self.imuCb, queue_size=5)
        rospy.Subscriber("vel_topic", TwistStamped, self.twistCb, queue_size=1)

    #north NED (roll) = East UNU
    #East NED (pitch) = North UNU
    #Down NED (yaw) = Up Enu
    def imuCb(self, msg):
        msg_out = Imu()

        msg_out.header = msg.header

        msg_out.orientation_covariance = msg.orientation_covariance

        msg_out.orientation.y = msg.orientation.x
        msg_out.orientation.x = msg.orientation.y
        msg_out.orientation.z = -msg.orientation.z
        msg_out.orientation.w = msg.orientation.w 
        
        self.imu_publisher.publish(msg_out)
        
    def twistCb(self, msg):
        msg_out = TwistWithCovarianceStamped()
        msg_out.header = msg.header
        msg_out.twist.twist = msg.twist
        msg_out.twist.covariance[0] = 2.0
        msg_out.twist.covariance[5] = 2.0
        msg_out.twist.covariance[10] = 2.0
        msg_out.twist.covariance[15] = 2.0 

        self.twist_publisher.publish(msg_out)

def main():
	rospy.init_node('ned_to_enu')
	NED_to_ENU()
	rospy.spin()
	
if __name__ == '__main__':
	main()
