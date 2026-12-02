#!/usr/bin/env python
import rospy
from std_msgs.msg import Float64

def node_1_cb(msg):
    print "1:", msg.data

def node_2_cb(msg):
    print "2:", msg.data

def node_3_cb(msg):
    print "3:", msg.data

def node_4_cb(msg):
    print "4:", msg.data

def node_5_cb(msg):
    print "5:", msg.data

def node_6_cb(msg):
    print "6:", msg.data

def node_7_cb(msg):
    print "7:", msg.data

def node_8_cb(msg):
    print "8:", msg.data

def node_9_cb(msg):
    print "9:", msg.data

def node_10_cb(msg):
    print "10:", msg.data

def node_11_cb(msg):
    print "11:", msg.data

def node_12_cb(msg):
    print "12:", msg.data

rospy.init_node("encoder_status_subscriber")

rospy.Subscriber("/nexus/encoder_health_1", Float64, node_1_cb)
rospy.Subscriber("/nexus/encoder_health_2", Float64, node_2_cb)
rospy.Subscriber("/nexus/encoder_health_3", Float64, node_3_cb)
rospy.Subscriber("/nexus/encoder_health_4", Float64, node_4_cb)
rospy.Subscriber("/nexus/encoder_health_5", Float64, node_5_cb)
rospy.Subscriber("/nexus/encoder_health_6", Float64, node_6_cb)
rospy.Subscriber("/nexus/encoder_health_7", Float64, node_7_cb)
rospy.Subscriber("/nexus/encoder_health_8", Float64, node_8_cb)
rospy.Subscriber("/nexus/encoder_health_9", Float64, node_9_cb)
rospy.Subscriber("/nexus/encoder_health_10", Float64, node_10_cb)
rospy.Subscriber("/nexus/encoder_health_11", Float64, node_11_cb)
rospy.Subscriber("/nexus/encoder_health_12", Float64, node_12_cb)

rospy.spin()