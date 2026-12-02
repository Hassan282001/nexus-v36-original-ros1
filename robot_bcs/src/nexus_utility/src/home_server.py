#!/usr/bin/env python

import rospy
import actionlib
from nexus_action_service_definition.msg import TrajectoryAction, TrajectoryGoal
from nexus_action_service_definition.msg import GripperAction, GripperGoal
from nexus_action_service_definition.msg import HomeAction

class HomeActionServer:
    def __init__(self):
        # Define trajectories and gripper action names
        trajectory_actions = ["left_delta_base_frame_trajectory_action",
                              "mid_delta_base_frame_trajectory_action",
                              "right_delta_base_frame_trajectory_action"]

        gripper_actions = ["left_gripper_action", "mid_gripper_action", "right_gripper_action"]

        # Create action clients
        self.trajectory_clients = [actionlib.SimpleActionClient(action, TrajectoryAction) for action in trajectory_actions]
        self.gripper_clients = [actionlib.SimpleActionClient(action, GripperAction) for action in gripper_actions]

        # Advertise the "home" action server
        self.server = actionlib.SimpleActionServer("home_deltas", HomeAction, self.execute_cb, auto_start=False)
        self.server.start()

    def send_goal_and_wait(self, client, goal, timeout_duration):
        if not self.server.is_preempt_requested():
            if client.wait_for_server(rospy.Duration(1.0)):
                client.send_goal(goal)
                completed_in_time = client.wait_for_result(timeout_duration)
                
                if self.server.is_preempt_requested():  # Check for preemption
                    client.cancel_goal()
                    self.server.set_preempted()
                    return False

                state = client.get_state()
                return state != actionlib.GoalStatus.ABORTED and completed_in_time

            else:
                rospy.logwarn(f"{client.action_client.ns} server is not available!")
            return False
        else:
            self.server.set_preempted()
            return False
    
    def execute_cb(self, goal):
        timeout_duration = rospy.Duration(3.0)

        trajectory_goal = TrajectoryGoal(x=0, y=0, z=-0.58, resolution=15, collision_avoidance=False,
                                         check_working_area=False, max_acceleration=[5,5,5], max_velocity=[5,5,5],
                                         sequence=TrajectoryGoal.TYPE_MOVE, profile=TrajectoryGoal.TYPE_STRAIGHT)

        gripper_goal = GripperGoal(close=False)  # Example: open for all grippers

        # Send goals and wait
        trajectories_completed = all([self.send_goal_and_wait(client, trajectory_goal, timeout_duration) for client in self.trajectory_clients])
        grippers_completed = all([self.send_goal_and_wait(client, gripper_goal, timeout_duration) for client in self.gripper_clients])
        
        if not trajectories_completed:
            rospy.logerr("One or more trajectory actions did not complete successfully!")
            self.server.set_aborted()
            return

        if not grippers_completed:
            rospy.logerr("One or more gripper actions did not complete successfully!")
            self.server.set_aborted()
            return
    
        # Set the "home" action as succeeded
        self.server.set_succeeded()

if __name__ == '__main__':
    rospy.init_node('home_action_server_node')
    server = HomeActionServer()
    rospy.spin()
