#!/usr/bin/env python
import rospy
import actionlib
import rosservice
from enum import Enum
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Empty
from nexus_frame_height.msg import FrameHeightAction, FrameHeightGoal
from nexus_action_service_definition.srv import pause, pauseRequest
from nexus_action_service_definition.srv import purge, purgeRequest


class BEDFRAME_STATE(Enum):
    
    MAX = 0
    DEFAULT = 1
    UNDEFINED = 2

class HeightClient:

    def __init__(self):
        self.wait_time = rospy.get_param("~bed_frame_movement_wait_time", 10)
        self.is_manual_collecting = rospy.get_param("~is_manual_collecting", False)
        self.is_teleop = False
        self.is_in_row = False

        self.state = BEDFRAME_STATE.UNDEFINED

        self.frame_height_client = actionlib.SimpleActionClient('frame_height', FrameHeightAction)
        self.frame_height_client.wait_for_server()

        self.rate = rospy.Rate(10)

        self.goal_done = None

        self.frame_state_pub = rospy.Publisher("is_bed_frame_default", Bool, queue_size=1, latch=True)
        self.cmd_vel_pub = rospy.Publisher("frame_height_server_cmd_vel", Twist, queue_size=1)
        self.is_teleop_sub = rospy.Subscriber("outphase_steering", Bool, self.teleop_cb)
        self.is_in_row_sub = rospy.Subscriber("is_in_row", Bool, self.in_row_cb)
        self.reset_pid_pub = rospy.Publisher("wheel_transition_completed", Empty, queue_size=1)

    def teleop_cb(self, msg):
        self.is_teleop = msg.data
        self.execute_task()

    def in_row_cb(self, msg):
        self.is_in_row = msg.data
        self.execute_task()

    def execute_task(self):
        if self.state == BEDFRAME_STATE.DEFAULT and (not self.is_in_row or self.is_teleop) and not self.is_manual_collecting:
            self.send_goal(go_to_max=True)
        elif self.state == BEDFRAME_STATE.MAX and ((self.is_in_row and not self.is_teleop) or self.is_manual_collecting):
            self.send_goal(go_to_max=False)
        elif self.state == BEDFRAME_STATE.UNDEFINED:
            if self.is_in_row or self.is_manual_collecting:
                self.send_goal(go_to_max=False)
            else:
                self.send_goal(go_to_max=True)

    def send_goal(self, go_to_max: bool):
        self.frame_height_client.cancel_all_goals()
        goal = FrameHeightGoal()
        goal.go_to_max = go_to_max
        self.frame_height_client.send_goal(goal, done_cb=self.goal_done_cb)
        self.goal_done = False
        start_time = rospy.get_time()
        while not rospy.is_shutdown() and (rospy.get_time() - start_time < self.wait_time) and not self.goal_done:
            self.cmd_vel_pub.publish(Twist())
            self.rate.sleep()
        self.state = BEDFRAME_STATE.MAX if go_to_max else BEDFRAME_STATE.DEFAULT
        self.reset_pid_pub.publish(Empty())
        self.frame_state_pub.publish(Bool(self.state == BEDFRAME_STATE.DEFAULT))

    def goal_done_cb(self, status, result):
        if status == 3:
            self.goal_done = True


if __name__ == '__main__':
    rospy.init_node('height_client')
    client = HeightClient()
    rospy.spin()
