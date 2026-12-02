#!/usr/bin/env python

import rospy
import actionlib
from nexus_action_service_definition.msg import HomeAction, HomeGoal  # Update with your actual action message import

def call_and_check_action_server():
    # Create a SimpleActionClient for "home" action
    client = actionlib.SimpleActionClient('home_deltas', HomeAction)

    # Wait for the server for 5 seconds
    if not client.wait_for_server(rospy.Duration(5.0)):
        rospy.logwarn("Action server did not become available within 5 seconds.")
        return False

    # Send the goal to the server
    goal = HomeGoal()  # Assuming the goal is empty as per definition
    client.send_goal(goal)

    # Wait for 15 seconds for a result
    if not client.wait_for_result(rospy.Duration(15.0)):
        rospy.logwarn("No result received in 15 seconds. Preempting.")
        client.cancel_goal()
        return False

    return True

if __name__ == '__main__':
    rospy.init_node('home_action_caller_node')

    if call_and_check_action_server():
        rospy.loginfo("Action completed successfully!")
    else:
        rospy.logwarn("Action did not complete successfully.")

    rospy.spin()
