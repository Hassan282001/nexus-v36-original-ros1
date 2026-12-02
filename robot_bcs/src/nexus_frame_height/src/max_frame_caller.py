#!/usr/bin/env python

import rospy
from std_msgs.msg import Float64
import time

def check_topic():
    topics = rospy.get_published_topics()
    for topic, type in topics:
        if topic == "/nexus/frame_absolute/command" and type == "std_msgs/Float64":
            return True
    return False

def publish_and_exit():
    pub = rospy.Publisher('/nexus/frame_absolute/command', Float64, queue_size=10)
    time.sleep(1)
    if check_topic():
        msg_to_send = Float64()
        msg_to_send.data = 120.0
        pub.publish(msg_to_send)
        rospy.loginfo("Published value to /nexus/frame_absolute/command: 120")
        time.sleep(1)
        rospy.signal_shutdown("Task completed")

if __name__ == '__main__':
    rospy.init_node('max_frame_height_publisher', anonymous=True)
    try:
        publish_and_exit()
    except rospy.ROSInterruptException:
        pass
