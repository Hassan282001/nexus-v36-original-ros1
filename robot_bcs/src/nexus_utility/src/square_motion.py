import math
import rospy
import sys
import time
import threading

from geometry_msgs.msg import Twist, Pose
from nav_msgs.msg import Odometry

from tf.transformations import euler_from_quaternion, quaternion_from_euler


node_name = "move"
odom_sub_name = "/nexus/four_wheel/odom"
vel_pub_name = "/nexus/cmd_vel"
vel_pub = None
odometry_sub = None

# ROS params
pub_rate = 0.1
queue_size = 2

# Variables containing the sensor information that can be used in the main program
odom_pose = None

def odometry_callback(data):
	global odom_pose
	odom_pose = data
	
def stop_movement():
    twist = Twist()
    twist.linear.x = 0; twist.linear.y = 0; twist.linear.z = 0
    twist.angular.x = 0; twist.angular.y = 0; twist.angular.z = 0
    vel_pub.publish(twist)
    time.sleep(5)
    
def get_z_rotation(orientation):
    (roll, pitch, yaw) = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
    return yaw
    
def normalize_angle(angle):
    res = angle
    while res > math.pi:
        res -= 2.0 * math.pi
    while res < -math.pi:
        res += 2.0 * math.pi
    return res
	
def move_forward_odom(d, speed=0.2):        
    x_init = odom_pose.pose.pose.position.x
    y_init = odom_pose.pose.pose.position.y
    # Set the velocity forward until distance is reached
    while math.sqrt((odom_pose.pose.pose.position.x - x_init)**2 + \
            (odom_pose.pose.pose.position.y - y_init)**2) <= d and not rospy.is_shutdown():
        print("[MOVE] moving {:.2f}".format(math.sqrt((odom_pose.pose.pose.position.x - x_init)**2 + \
        (odom_pose.pose.pose.position.y - y_init)**2)) +  "m of " + str(d) + "m")
        msg = Twist()
        msg.linear.x = speed
        msg.angular.z = 0
        vel_pub.publish(msg)
        time.sleep(pub_rate)
    stop_movement()

def rotate_cw_odom(a_degrees, ang_speed= -1.0):
    target = math.radians(a_degrees)
    last_angle = get_z_rotation(odom_pose.pose.pose.orientation)
    turn_angle = 0

    while abs(turn_angle) <= abs(target) and not rospy.is_shutdown():
        print("[TURN] moving %0.2f over: %0.2f" % (abs(math.degrees(turn_angle)), math.degrees(target)))
        msg = Twist()
        msg.angular.z = ang_speed
        msg.linear.x = 0
        vel_pub.publish(msg)
        
        rotation = get_z_rotation(odom_pose.pose.pose.orientation)
        delta_angle = normalize_angle(rotation - last_angle)
        turn_angle += delta_angle
        last_angle = rotation
        
        time.sleep(pub_rate)
    stop_movement()


def movements():
    forward_speed = 0.05
    rotate_speed = 0.05
    distance = 10
    print("Starting movements!")
    while odom_pose is None and not rospy.is_shutdown():
        time.sleep(0.1)
    move_forward_odom(distance, forward_speed)
    rotate_cw_odom(90, rotate_speed)
    move_forward_odom(distance, forward_speed)
    rotate_cw_odom(90, rotate_speed)
    move_forward_odom(distance, forward_speed)
    rotate_cw_odom(90, rotate_speed)
    move_forward_odom(distance, forward_speed)
    rotate_cw_odom(90, rotate_speed)


rospy.init_node(node_name, log_level=rospy.INFO)
odometry_sub = rospy.Subscriber(odom_sub_name, Odometry, callback=odometry_callback, queue_size=queue_size)
vel_pub = rospy.Publisher(vel_pub_name, Twist, queue_size=queue_size)

move_t = threading.Thread(target=movements)
move_t.daemon=True
move_t.start()

while not rospy.is_shutdown():
   rospy.spin()