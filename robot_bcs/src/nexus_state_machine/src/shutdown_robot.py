#!/usr/bin/env python3
import rospy
from threading import Thread
from nexus_action_service_definition.srv import shutdownRobot

def start_service() -> None:
    shutdown_srv: rospy.ServiceProxy = rospy.ServiceProxy("/nexus/shutdown_robot", shutdownRobot)
    try:
        shutdown_srv()
    except rospy.ServiceException as err:
        rospy.logfatal("Failed to call shutdown sequence service: " + str(err))

if __name__ == "__main__":
    try:
        rospy.init_node("shutdown_sequence_caller")
        rospy.wait_for_service("/nexus/shutdown_robot", timeout=5)
    except rospy.ROSException as err:
        rospy.loginfo(f"Shutdown Robot Service is not available: {err}")
        exit(1)

    timeout: int = float(rospy.get_param("~timeout", 30.0))  # number of seconds to wait before skipping over shutdown sequence
    
    service_thread: Thread = Thread(target=start_service, daemon=True)
    service_thread.start()
    service_thread.join(timeout)
    if service_thread.is_alive():
        rospy.loginfo(f"Shutdown Sequence did not complete before timeout ({timeout} seconds).")
    else:
        rospy.loginfo("Shutdown Sequence Successful")
        

    
