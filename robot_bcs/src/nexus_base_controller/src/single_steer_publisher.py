#!/usr/bin/env python
import rospy
from std_msgs.msg import Float64
from nexus_action_service_definition.msg import linakP

steering_angle = 0

def steeringAngleCB(v):
    global steering_angle
    steering_angle = v.data

def main():
    rospy.init_node('single_steer_publisher')
    rospy.Subscriber("/nexus/single_steer_command", Float64, steeringAngleCB)
    fr_pub = rospy.Publisher("/nexus/fr_r/command", linakP, queue_size=1)
    fl_pub = rospy.Publisher("/nexus/fl_r/command", linakP, queue_size=1)
    bl_pub = rospy.Publisher("/nexus/bl_r/command", linakP, queue_size=1)
    br_pub = rospy.Publisher("/nexus/br_r/command", linakP, queue_size=1)

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        msg = linakP()
        msg.header.stamp = rospy.Time.now()
        global steering_angle
        msg.pos = steering_angle
        fr_pub.publish(msg)
        msg.pos = 0
        fl_pub.publish(msg)
        msg.pos = 0
        bl_pub.publish(msg)
        msg.pos = 0
        br_pub.publish(msg)
        rate.sleep()

if _name_ == '_main_':
	main()