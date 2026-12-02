#!/usr/bin/env python
import rospy
import actionlib
import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from mpl_toolkits.mplot3d import Axes3D
import scipy.optimize as optimize
import time
from nexus_action_service_definition.msg import floatArray, floatArrays
from nexus_action_service_definition.msg import GripperOptimizationAction, GripperOptimizationGoal

grip_length = 0.1
grip_width_max = 0.02

def visualize(rect, ids, rotation, grip_width_max, rotation_angle, success, crop_neighbors, weed_neighbors, current_weed):
    print ("num enclosed ", len(ids))
    if rotation:
        gxyt = np.array([grip_width_max, rect[0], rect[1], rect[2]])
    else:
        gxyt = np.array([grip_width_max, rect[0], rect[1], rotation_angle])

    display(gxyt, ids, success, crop_neighbors, weed_neighbors, current_weed)

def display(gxyt, ids, success, crop_neighbors, weed_neighbors, current_weed):
    
    fig = plt.figure()
    ax = fig.add_subplot(111)
    ax.set_aspect('equal', adjustable='box')

    for i in range(len(crop_neighbors)):
        xy = crop_neighbors[i].array
        plt.plot(xy[0],xy[1], 'go')         
        
    for i in range(len(weed_neighbors)):    
        xy = weed_neighbors[i].array
        
        if i in ids:
            print (xy[0],xy[1])
            plt.plot(xy[0],xy[1], 'gx')           
        else:
            plt.plot(xy[0],xy[1], 'rx')  

    if not success:
        plt.plot(current_weed[0],current_weed[1], 'yx') 
    else:
        plt.plot(current_weed[0],current_weed[1], 'bx')           

    g = gxyt[0]
    x = gxyt[1]
    y = gxyt[2]
    
    plt.plot(x,y, 'b.') 

    # if self.rotation: 
    theta = -gxyt[3]
    rect = patches.Rectangle((0,0),grip_length*2, g*2, angle = theta *180/np.pi, linewidth=1,edgecolor='b',facecolor='none')

    xcr = np.cos(theta) * grip_length - np.sin(theta) * g
    ycr = np.sin(theta) * grip_length + np.cos(theta) * g
    xt = x - xcr
    yt = y - ycr

    rect.set_xy((xt,yt))
    # else:
    #     rect = patches.Rectangle((x-self.grip_length, y-g),self.grip_length*2,g*2,linewidth=1,edgecolor='b',facecolor='none')

    ax.add_patch(rect)
    limit = [-0.4, 0.4,  -0.4 ,0.4]
    plt.axis(limit) 
    plt.show()


#TODO add a comment for each test, what is doing? what other conditions should we test for?

def test_random():
    
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_random')
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()
    g.rotation = True

    np.random.seed(6)
    nWeed = 20
    nCrop = 20
    limit = [-0.4, 0.4, -0.4, 0.4]
    weeds = (np.random.rand(nWeed,2) * (limit[1]-limit[0]))+limit[0]
    crops = (np.random.rand(nCrop,2) * (limit[3]-limit[2]))+limit[2]

    target_weed = np.array(weeds[0])

    # Target weed
    g.target_weed.array = target_weed

    g.weed_neighbors.arrays.append(g.target_weed)
    
    # weed neighbors
    for i in range(nWeed-1):
        f1 = floatArray()
        f1.array = np.array(weeds[i+1])
        g.weed_neighbors.arrays.append(f1)


    # crop_neighbors
    for i in range(nCrop-1):
        f1 = floatArray()
        f1.array = np.array(crops[i+1])
        g.crop_neighbors.arrays.append(f1)
    
    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))

    _as.send_goal_and_wait(g)

    result = _as.get_result()
    assert result.success == True, "Should be true"
    visualize(
        [result.x,result.y,-result.t], 
        result.ids,
        g.rotation, 
        grip_width_max, 
        None, 
        result.success, 
        g.crop_neighbors.arrays, 
        g.weed_neighbors.arrays,
        g.target_weed.array)

def test_no_optimization_fail():
    
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_no_optimizaton_fail')
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()
    g.rotation = False
    g.rotation_angle = 0.0
    
    np.random.seed(6)
    nWeed = 20
    nCrop = 20
    limit = [-0.4, 0.4, -0.4, 0.4]
    weeds = (np.random.rand(nWeed,2) * (limit[1]-limit[0]))+limit[0]
    crops = (np.random.rand(nCrop,2) * (limit[3]-limit[2]))+limit[2]

    target_weed = np.array(weeds[10])

    # Target weed
    g.target_weed.array = target_weed

    g.weed_neighbors.arrays.append(g.target_weed)
    
    # weed neighbors
    for i in range(nWeed-1):
        f1 = floatArray()
        f1.array = np.array(weeds[i+1])
        g.weed_neighbors.arrays.append(f1)


    # crop_neighbors
    for i in range(nCrop-1):
        f1 = floatArray()
        f1.array = np.array(crops[i+1])
        g.crop_neighbors.arrays.append(f1)
    
    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))

    _as.send_goal_and_wait(g)
    result = _as.get_result()

    #assert result.success == False, "Should be false"
    assert result.success == True, "Should be true"
    visualize(
        [result.x,result.y,-result.t], 
        result.ids,
        g.rotation, 
        grip_width_max, 
        g.rotation_angle, 
        result.success, 
        g.crop_neighbors.arrays, 
        g.weed_neighbors.arrays,
        g.target_weed.array)

def test_fixed_rtation():
    
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_fixed_rtation')
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()

    g.rotation = False
    g.rotation_angle = 0
    
    np.random.seed(6)
    nWeed = 20
    nCrop = 20
    limit = [-0.4, 0.4, -0.4, 0.4]
    weeds = (np.random.rand(nWeed,2) * (limit[1]-limit[0]))+limit[0]
    crops = (np.random.rand(nCrop,2) * (limit[3]-limit[2]))+limit[2]

    target_weed = np.array(weeds[0])

    # Target weed
    g.target_weed.array = target_weed

    g.weed_neighbors.arrays.append(g.target_weed)
    
    # weed neighbors
    for i in range(nWeed-1):
        f1 = floatArray()
        f1.array = np.array(weeds[i+1])
        g.weed_neighbors.arrays.append(f1)


    # crop_neighbors
    for i in range(nCrop-1):
        f1 = floatArray()
        f1.array = np.array(crops[i+1])
        g.crop_neighbors.arrays.append(f1)
    
    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))

    _as.send_goal_and_wait(g)

    result = _as.get_result()

    assert result.success == True, "Should be True"
    visualize(
        [result.x,result.y,-result.t], 
        result.ids,
        g.rotation, 
        grip_width_max, 
        g.rotation_angle, 
        result.success, 
        g.crop_neighbors.arrays, 
        g.weed_neighbors.arrays,
        g.target_weed.array)


def test_normal():
    
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_normal')
    
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    print ("foiund serrver")
    
    g = GripperOptimizationGoal()
    g.rotation = True

    # Target weed
    g.target_weed.array = [-0.03, 0]

    g.weed_neighbors.arrays.append(g.target_weed)

    # weed neighbors
    f1 = floatArray()
    f1.array = [0.05, -0.05]
    g.weed_neighbors.arrays.append(f1)

    f2 = floatArray()
    f2.array = [-0.05, 0.05]
    g.weed_neighbors.arrays.append(f2)
    
    f2 = floatArray()
    f2.array = [-0.05, 0.1]
    g.weed_neighbors.arrays.append(f2)

    # crop_neighbors
    f1 = floatArray()
    f1.array = [0.01, 0.0]
    g.crop_neighbors.arrays.append(f1)

    f1 = floatArray()
    f1.array = [-0.1, 0.0]
    g.crop_neighbors.arrays.append(f1)

    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))

    _as.send_goal_and_wait(g)

    result = _as.get_result()
    assert result.success == True, "Should be true"
    visualize(
        [result.x,result.y,-result.t], 
        result.ids,
        g.rotation, 
        grip_width_max, 
        None, 
        result.success, 
        g.crop_neighbors.arrays, 
        g.weed_neighbors.arrays,
        g.target_weed.array)

def test_weed_target():
    
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_weed_target')
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()
    g.rotation = True

    # Target weed

    # weed neighbors
    f1 = floatArray()
    f1.array = [0.05, -0.05]
    g.weed_neighbors.arrays.append(f1)

    f2 = floatArray()
    f2.array = [-0.05, 0.05]
    g.weed_neighbors.arrays.append(f2)
    
    f2 = floatArray()
    f2.array = [-0.05, 0.1]
    g.weed_neighbors.arrays.append(f2)

    # crop_neighbors
    f1 = floatArray()
    f1.array = [0.01, 0.0]
    g.crop_neighbors.arrays.append(f1)

    f1 = floatArray()
    f1.array = [-0.1, 0.0]
    g.crop_neighbors.arrays.append(f1)

    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))

    _as.send_goal_and_wait(g)

    result = _as.get_result()
    assert result.success == False, "Should be true"
    
def test_no_weed():
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_no_weed')

    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()
    g.rotation = True

    # Target weed

    # weed neighbors

    # crop_neighbors
    f1 = floatArray()
    f1.array = [0.01, 0.0]
    g.crop_neighbors.arrays.append(f1)

    f1 = floatArray()
    f1.array = [-0.1, 0.0]
    g.crop_neighbors.arrays.append(f1)

    g.weed_neighbor_ids = range(len(g.crop_neighbors.arrays))

    _as.send_goal_and_wait(g)

    result = _as.get_result()
    assert result.success == False, "Should be true"

def test_no_weed_neighbor():
    
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_no_weed_neighbor')
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()
    g.rotation = True

    # Target weed
    g.target_weed.array = [-0.03, 0]

    g.weed_neighbors.arrays.append(g.target_weed)

    # weed neighbors

    # crop_neighbors
    f1 = floatArray()
    f1.array = [0.01, 0.0]
    g.crop_neighbors.arrays.append(f1)

    f1 = floatArray()
    f1.array = [-0.1, 0.0]
    g.crop_neighbors.arrays.append(f1)

    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))

    _as.send_goal_and_wait(g)

    result = _as.get_result()
    assert result.success == True, "Should be true"
    visualize(
        [result.x,result.y,-result.t], 
        result.ids, 
        g.rotation, 
        grip_width_max, 
        None, 
        result.success, 
        g.crop_neighbors.arrays, 
        g.weed_neighbors.arrays,
        g.target_weed.array)

def test_no_crop_neighbors():
    
    rospy.init_node('action_caller')
    rospy.loginfo('TEST test_no_crop_neighbors')
    _as = actionlib.SimpleActionClient("gripper_optimize", GripperOptimizationAction)
    _as.wait_for_server()
    
    g = GripperOptimizationGoal()
    g.rotation = True

    # Target weed
    g.target_weed.array = [-0.03, 0]

    g.weed_neighbors.arrays.append(g.target_weed)

    # weed neighbors
    f1 = floatArray()
    f1.array = [0.05, -0.05]
    g.weed_neighbors.arrays.append(f1)

    f2 = floatArray()
    f2.array = [-0.05, 0.05]
    g.weed_neighbors.arrays.append(f2)
    
    f2 = floatArray()
    f2.array = [-0.05, 0.1]
    g.weed_neighbors.arrays.append(f2)

    # crop_neighbors

    g.weed_neighbor_ids = range(len(g.weed_neighbors.arrays))

    _as.send_goal_and_wait(g)

    result = _as.get_result()
    assert result.success == True, "Should be true"
    visualize(
        [result.x,result.y,-result.t], 
        result.ids, 
        g.rotation, 
        grip_width_max, 
        None, 
        result.success, 
        g.crop_neighbors.arrays, 
        g.weed_neighbors.arrays,
        g.target_weed.array)
    
    
if __name__ == "__main__":
    #test_weed_target()
    test_no_crop_neighbors()
    #test_normal()
    #test_random()
    #test_no_optimization_fail()
    #test_fixed_rtation()
    #test_no_weed_neighbor()
    
