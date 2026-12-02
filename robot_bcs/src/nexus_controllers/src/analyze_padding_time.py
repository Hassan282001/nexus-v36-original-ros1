#!/usr/bin/env python
import rospy 
from std_msgs.msg import Float64 
from geometry_msgs.msg import Point
import rosbag
import numpy as np

def main():
    import argparse
    parser = argparse.ArgumentParser("")
    parser.add_argument("-f", required=True)
    args = parser.parse_args()
    bagfile = args.f

    reference_topic = "/nexus/reference_topic_mid"
    termination_topic = "/nexus/mid_delta_termination_topic"
    pose_reference_topic = "/nexus/reference_pose_mid"

    found_ref = False

    arr = []
    bag = rosbag.Bag(bagfile)
    for topic, msg, t in bag.read_messages(topics=[]):
        if topic == reference_topic:
            reference_msg = msg    
            found_ref = True

        elif topic == termination_topic:
            term_msg = msg
        
            if found_ref:    
                print term_msg, reference_msg
                diff = term_msg.data - reference_msg.data
                print diff
                print '\n'
                arr.append(diff)
                #print "av ", av 
                found_ref = False
            else:
                print ("do not have necessary info! ", term_msg)
                
    bag.close()

    print ("mean " , np.mean(np.array(arr)))



if __name__ == "__main__":
    main()