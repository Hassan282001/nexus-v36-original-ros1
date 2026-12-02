#!/usr/bin/env python 
import rospy
from nexus_action_service_definition.srv import virtualStart

def main():
    rospy.init_node('auto_start_caller')
    
    rospy.wait_for_service('/nexus/virtual_start')  
    vstart = rospy.ServiceProxy('/nexus/virtual_start', virtualStart)
    try:
        vstart()
    except rospy.ServiceException as exc:
        rospy.logfatal("failed to call virtual start")

    rospy.sleep(2.5)

    try:
        vstart()
    except rospy.ServiceException as exc:
        rospy.logfatal("failed to call virtual start")

if __name__ == "__main__":
    main()

