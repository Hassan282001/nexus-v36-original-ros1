#!/usr/bin/env python
import rospy
import argparse
import rosbag
import cv2
from cv_bridge import CvBridge
import numpy as np
import actionlib
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from mpl_toolkits.mplot3d import Axes3D
import scipy.optimize as optimize
import time
from nexus_action_service_definition.msg import floatArray, floatArrays
from nexus_action_service_definition.msg import GripperOptimizationAction, GripperOptimizationGoal

bridge = CvBridge()

def radtodegree(angle):
    return 180 * angle / np.pi
    
def action_caller(weeds, crops, index=0):    
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()
    
    np.random.seed(6)
    nWeed = weeds.shape[0]
    nCrop = crops.shape[0]

    print ("nCrop ", nCrop)
    print ("nWeed ", nWeed)
    limit = [-0.4, 0.4, -0.4, 0.4]
    
    target_weed = np.array(weeds[index])

    # Target weed
    g.target_weed.array = target_weed
    g.weed_neighbors.arrays.append(g.target_weed)
    
    # weed neighbors
    for i in range(nWeed-1):
        f1 = floatArray()
        f1.array = np.array(weeds[i+1])
        g.weed_neighbors.arrays.append(f1)

    # crop_neighbors
    for i in range(nCrop):
        f1 = floatArray()
        f1.array = np.array(crops[i])
        g.crop_neighbors.arrays.append(f1)
    
    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))
    print (g)
    _as.send_goal_and_wait(g)
    result = _as.get_result()
    
    return result

def process(image, weed, crop):

    cv_image = bridge.compressed_imgmsg_to_cv2(image, desired_encoding='passthrough')

    uv_weed = []
    for w in weed.boxes:
        uv_weed.append((w.u, w.v))

    uv_crop = []
    for w in crop.boxes:
        uv_crop.append((w.u, w.v))

    for uv in uv_weed:
        cv_image = cv2.circle(cv_image, (int(uv[0]), int(uv[1])), 5, (0,0,255), -1)

    for uv in uv_crop:
        cv_image = cv2.circle(cv_image, (int(uv[0]), int(uv[1])), 5, (0,255,0), -1)

    #cv2.imshow("image", cv_image)
    
    weeds = [[w.delta[0], w.delta[1]] for w in weed.boxes]
    crops = [[w.delta[0], w.delta[1]] for w in crop.boxes]
    
    if not len(weeds):
        return
    
    weeds = np.array(weeds)
    crops = np.array(crops)
    
    result = action_caller(weeds, crops, 0)

    return result

def convert(angle, delta_name):
    if (delta_name == "left_delta" or delta_name == "right_delta"):
        if (angle == 0):
            theta = np.pi/2
        elif (angle > 0):
            theta = angle - np.pi/2;
        else:
            theta = np.pi/2 + angle;

        return theta

    else:
        return angle

def main():
    rospy.init_node('bag_tester')

    bagfile = rospy.get_param("~bagfile_path")
    delta_name = rospy.get_param("~delta_name")
    
    bag = rosbag.Bag(bagfile, 'r')
    
    got_crop = False
    got_weed = False
    got_image = False

    image_topic = 'measurement_image/compressed'
    weed_topic = 'weed_measurements'
    crop_topic = 'crop_measurements'
    topics = [image_topic, weed_topic, crop_topic]

    for to, msg, t in bag.read_messages(topics=topics):	
        print (to)
        if (to == image_topic) and not got_image:
            got_image = True
            image = msg
        if (to == weed_topic) and not got_weed:
            got_weed = True 
            weed = msg 
        if (to == crop_topic) and not got_crop:
            got_crop = True
            crop = msg

        if (got_image and got_weed and got_crop):
            result = process(image, weed, crop)
            print "result "
            print (result)

            print ("angle")
            print (radtodegree(result.t))

            print ("converted")
            print (radtodegree(convert(result.t, delta_name)))
            print "---------------------\n\n\n"

            got_image = False
            got_weed = False
            got_crop = False

        if rospy.is_shutdown():
            break   
        #print (msg._type)

    bag.close()
if __name__ == "__main__":
    main()