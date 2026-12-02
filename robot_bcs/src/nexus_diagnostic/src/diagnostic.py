#!/usr/bin/env python
import rospy
import rostopic
import actionlib
from std_msgs.msg import Float32
from nexus_pause_control.msg import PauseAction, PauseResult, PauseGoal
from nexus_delta_setter.srv import getDeltaActivity

SEVCON_NODE_ID_MAP = {1: "fr_v", 2: "fl_v", 3: "bl_v", 4: "br_v"}

class Diagnostics:
    def __init__(self, conditions, topics):
        self.conditions = conditions
        self.topics = topics
        self.create_callback()
    
    def create_callback(self):
        self._ros_hz = rostopic.ROSTopicHz(10)
        prefix = "system_diagnostics/frequency/"
        for topic in self.topics:
            name = topic["name"]
            rospy.Subscriber(f"/nexus/{name}", rospy.AnyMsg, self._ros_hz.callback_hz, callback_args=name)
            topic["frequency_publisher"] = rospy.Publisher(f"{prefix}{name}", Float32, queue_size=1, latch=True)
            topic["last_check"] = rospy.Time.now()

    def validate_hz(self):
        error = []
        error_hz = []
        for topic in self.topics :
            if topic["condition"] in self.conditions.keys() and not self.conditions[topic["condition"]]:
                continue
            if topic["monitor"]:
                status = self._ros_hz.get_hz(topic["name"])
                hz = status[0] if status is not None else 0
                topic["frequency_publisher"].publish(Float32(hz))
                if hz < topic["threshold"]:
                    if rospy.Time.now() - topic["last_check"] > rospy.Duration(topic["timer"]): 
                        error.append(topic["name"])
                        error_hz.append(hz)
                else :
                    topic["last_check"] = rospy.Time.now()
        return error, error_hz

def pause_robot(pause_caller_client, pause):
    target = PauseGoal()
    target.pause = pause
    pause_caller_client.send_goal(target)
    pause_caller_client.wait_for_result()
    return pause

def print_logic(prev, next, hz, print_action):
    if prev == next :
        return
    message = ""
    message += "\nPause Sources:\n----------\n"
    for i in range(len(next)):
        message += f"- {next[i]} : {hz[i]}\n"
    print_action(message)

def pause_logic(error_topic_list, pause_state, pause_action):
    if len(error_topic_list) == 0 and pause_state:
        return pause_action(False)

    if len(error_topic_list) > 0 and not pause_state:
        return pause_action(True)
    
    return pause_state 

def main() :
    rospy.init_node("nexus_diagnostic_pause_caller")

    conditions = {}

    # TODO : Investigate the get_dela_activity + the need of try/except.
    #        The launch parameters may never be use.
    try:
        rospy.logwarn("[DiagnosticPauseCaller] waiting for get_delta_activity service indefinitely....")
        rospy.wait_for_service("get_delta_activity")
        rospy.loginfo("[DiagnosticPauseCaller]: get_delta_activity found!")
        get_delta_activity = rospy.ServiceProxy("get_delta_activity", getDeltaActivity)
        delta_activity = get_delta_activity()
        conditions['using_delta_left'] = delta_activity.delta_left
        conditions['using_delta_mid'] = delta_activity.delta_mid
        conditions['using_delta_right'] = delta_activity.delta_right
    except rospy.ROSException:
        rospy.logerr("Service get_delta_activity not available.")
        conditions['using_delta_left'] = rospy.get_param("~using_delta_left", False)
        conditions['using_delta_mid'] = rospy.get_param("~using_delta_mid", False)
        conditions['using_delta_right'] = rospy.get_param("~using_delta_right", False)

    topics = rospy.get_param("/nexus/topics")

    # Read the 'exclusion_list' parameter
    if rospy.has_param('~exclusion_list'):
        exclusion_list = rospy.get_param('~exclusion_list')
        rospy.loginfo("Exclusion list: %s", exclusion_list)
    else:
        rospy.logwarn("Parameter 'exclusion_list' not set.")

    # Filter function to check if a topic should be excluded
    def should_exclude_sevcon_topic(topic_name):
        for sevcon_key, sevcon_value in SEVCON_NODE_ID_MAP.items():
            if sevcon_value in topic_name and sevcon_key in exclusion_list:
                print ("sevcon_key, sevcon_value")
                print (sevcon_key, sevcon_value)
                print ("topic_name, exclusion_list")
                print (topic_name, exclusion_list)    
                return True
        return False

    # Filtering topics based on SEVCON_NODE_ID_MAP values and exclusion_list
    filtered_topics = [topic for topic in topics if not should_exclude_sevcon_topic(topic['name'])]

    pause_enable = rospy.get_param("~pause_enable", True)
    pause_caller_client = actionlib.SimpleActionClient("pause_robot_interface_diagnostics", PauseAction)
    pause_caller_client.wait_for_server()
    diag = Diagnostics(conditions, filtered_topics)

    pause_state = False
    prev_res = []

    def pause_action(value) :
        pause_robot(pause_caller_client, value)
        return value
    
    print_logic(["a"],[], [], print) #initial empty pause print
    
    while not rospy.is_shutdown():
        rospy.sleep(1)
        res, hz = diag.validate_hz()

        if pause_enable :
            print_logic(prev_res, res, hz, print)
            pause_state = pause_logic(res, pause_state, pause_action)
        else :
            if pause_state :
                print_logic(prev_res, [], [], print)
                pause_state = pause_action(False) 
        prev_res = res

if __name__ == "__main__":
    main()
