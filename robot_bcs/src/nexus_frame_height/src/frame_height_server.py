#!/usr/bin/env python
import rospy
import tf2_ros
from std_msgs.msg import Float64
from nexus_frame_height.msg import FrameHeightAction, FrameHeightResult
import actionlib
import numpy as np

def interpolate_height(height_map, input_number):
    # Sort the keys of the dictionary
    sorted_keys = sorted(height_map.keys())

    # Check if the input number is within the range of the keys
    if input_number < sorted_keys[0] or input_number > sorted_keys[-1]:
        raise ValueError("Input number is out of range")

    # Find the surrounding keys
    lower_key = None
    upper_key = None
    for key in sorted_keys:
        if key <= input_number:
            lower_key = key
        if key >= input_number and upper_key is None:
            upper_key = key

    # If the input number matches a key, return its corresponding value
    if input_number in height_map:
        return height_map[input_number]

    # Linear interpolation
    lower_value = height_map[lower_key]
    upper_value = height_map[upper_key]
    interpolated_value = lower_value + (upper_value - lower_value) * ((input_number - lower_key) / (upper_key - lower_key))
    
    return interpolated_value


class HeightServer:
    def __init__(self):
        self.height_map = dict({12: 45.0, 
                                9: 120.0, 
                                6: 209.0, 
                                3: 273.0, 
                                0: 347.0})

        self.max_bed_height =  rospy.get_param("~max_bed_height", 9)
        self.bed_height = rospy.get_param("~bed_height", 6)
        
        if not self.max_bed_height in self.height_map.keys():
            rospy.logfatal("Error: Max bed height {} is not valid, must be in {}".format(self.max_bed_height, sorted(list(self.height_map.keys()))))
            return

        if self.bed_height > max(self.height_map.keys()):
            rospy.logfatal("Error: Bed height {} is not valid, must be less than {}".format(self.bed_height, max(self.height_map.keys())))
            return
        
        if self.bed_height < min(self.height_map.keys()):
            rospy.logfatal("Error: Bed height {} is not valid, must be greater than {}".format(self.bed_height, min(self.height_map.keys())))
            return
        
        if self.bed_height > self.max_bed_height:
            rospy.logfatal("Error: Requested bed height {} violates max bed height limit of {}".format(self.bed_height, self.max_bed_height))
            return
            
        self.height_9 = None
        self.height_10 = None
        self.height_11 = None
        self.height_12 = None

        self.sub_9 = rospy.Subscriber("node_9/feedback/mm", Float64, self.height_9_cb)
        self.sub_10 = rospy.Subscriber("node_10/feedback/mm", Float64, self.height_10_cb)
        self.sub_11 = rospy.Subscriber("node_11/feedback/mm", Float64, self.height_11_cb)
        self.sub_12 = rospy.Subscriber("node_12/feedback/mm", Float64, self.height_12_cb)

        self.rate = rospy.Rate(4)

        while self.height_9 is None and not rospy.is_shutdown():
            rospy.logwarn_throttle(1, "waiting to receive height of node 9..")
            self.rate.sleep()
        rospy.loginfo_throttle(1, "received height of node 9!")
        
        while self.height_10 is None and not rospy.is_shutdown():
            rospy.logwarn_throttle(1, "waiting to receive height of node 10..")
            self.rate.sleep()
        rospy.loginfo_throttle(1, "received height of node 10!")
        
        while self.height_11 is None and not rospy.is_shutdown():
            rospy.logwarn_throttle(1, "waiting to receive height of node 11..")
            self.rate.sleep()
        rospy.loginfo_throttle(1, "received height of node 11!")
        
        while self.height_12 is None and not rospy.is_shutdown():
            rospy.logwarn_throttle(1, "waiting to receive height of node 12..")
            self.rate.sleep()
        rospy.loginfo_throttle(1, "received height of node 12!")
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.pub = rospy.Publisher("frame_absolute/command", Float64, queue_size=1, latch=True)

        self.server = actionlib.SimpleActionServer('frame_height', FrameHeightAction, execute_cb=self.execute_height_cb, auto_start=False)
        self.server.start()

    def height_9_cb(self, msg):
        self.height_9 = msg.data

    def height_10_cb(self, msg):
        self.height_10 = msg.data

    def height_11_cb(self, msg):
        self.height_11 = msg.data

    def height_12_cb(self, msg):
        self.height_12 = msg.data

    def execute_height_cb(self, goal):
        required_height = self.height_map[self.max_bed_height] if goal.go_to_max else interpolate_height(self.height_map, self.bed_height)

        if abs(self.height_9 - required_height) < 1:
            rospy.loginfo("Already at bed height {}".format(self.convert_mm_to_in(required_height)))
            result = FrameHeightResult()
            result.success = True
            result.message = "Already at bed height"
            self.server.set_succeeded(result)
            return
        
        if not self.check_transformations():
            rospy.logerr("Required transformations do not exist")
            result = FrameHeightResult()
            result.success = False
            result.message = "Required transformations do not exist"
            self.server.set_aborted(result)
            return
        
        rospy.loginfo(f"Moving frame to {self.convert_mm_to_in(required_height)}")
        
        msg = Float64()
        msg.data = required_height    
        self.pub.publish(msg)
        
        while not rospy.is_shutdown() and \
              abs(self.height_9 - required_height) > 1 and \
              abs(self.height_10 - required_height) > 1 and \
              abs(self.height_11 - required_height) > 1 and \
              abs(self.height_12 - required_height) > 1:
                if self.server.is_preempt_requested():
                    rospy.logwarn('Preempted Due to Timeout')
                    self.server.set_preempted()
                    return
                
                rospy.logwarn_throttle(1, "Waiting to reach the required height...")
                self.rate.sleep()
        
        rospy.loginfo(f"Successfully reached height of {self.convert_mm_to_in(required_height)}")
        
        result = FrameHeightResult()
        result.success = True
        result.message = "Successfully reached the required height"
        self.server.set_succeeded(result)
        return
    
    def convert_mm_to_in(self, input_value: float) -> float:
        #return list(self.height_map.keys())[list(self.height_map.values()).index(mm)]
        # Sort the items of the dictionary by value
        sorted_items = sorted(self.height_map.items(), key=lambda x: x[1])

        # Unzip the sorted items into keys and values lists
        sorted_keys, sorted_values = zip(*sorted_items)

        # Check if the input value is within the range of the values
        if input_value < sorted_values[0] or input_value > sorted_values[-1]:
            raise ValueError("Input value is out of range")

        # Find the surrounding values
        lower_index = None
        upper_index = None
        for i, value in enumerate(sorted_values):
            if value <= input_value:
                lower_index = i
            if value >= input_value and upper_index is None:
                upper_index = i

        # If the input value matches a value in the map, return its corresponding key
        if input_value in sorted_values:
            return sorted_keys[sorted_values.index(input_value)]

        # Linear interpolation to find the interpolated key
        lower_key = sorted_keys[lower_index]
        upper_key = sorted_keys[upper_index]
        lower_value = sorted_values[lower_index]
        upper_value = sorted_values[upper_index]
        interpolated_key = lower_key + (upper_key - lower_key) * ((input_value - lower_value) / (upper_value - lower_value))
        
        return interpolated_key

    def check_transformations(self):
        required_transforms = [
            ("base_footprint", "mid_delta_base_frame"),
            ("base_footprint", "left_delta_base_frame"),
            ("base_footprint", "right_delta_base_frame"),
            ("base_footprint", "left_overhead_link"),
            ("base_footprint", "mid_overhead_link"),
            ("base_footprint", "right_overhead_link")
        ]

        for source, target in required_transforms:
            if not self.tf_buffer.can_transform(source, target, rospy.Time(0), rospy.Duration(1)):
                return False
        return True

if __name__ == '__main__':
    
    rospy.init_node('frame_height_server')
    server = HeightServer()
    rospy.spin()
