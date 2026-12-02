#!/usr/bin/env python
import rospy
import matplotlib.pyplot as plt
from geometry_msgs.msg import Point
from moving_average import TimeBasedMovingAverageFilter
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
# Add other necessary imports
import math
import threading
import tf.transformations as tft

# Use a lock to ensure thread-safe updates to the plot data
data_lock = threading.Lock()

# Dictionary to store the previous message for each GPS-related topic
prev_msg = {'/nexus/gps_position': None}

topics = ['/nexus/four_wheel/odom', '/nexus/gps_position']
filters = {
    topic: {
        'x': TimeBasedMovingAverageFilter(1.0),
        'y': TimeBasedMovingAverageFilter(1.0),
        'yaw': TimeBasedMovingAverageFilter(1.0)  # Add yaw velocity filter
    } for topic in topics
}


gl_data = {
    topic: {
        'timestamps': [],
        'original_values_x': [], 'smoothed_values_x': [],
        'original_values_y': [], 'smoothed_values_y': [],
        'original_values_yaw': [], 'smoothed_values_yaw': []  # Add yaw velocity storage
    } for topic in topics
}

def callback_odometry(data, topic):
    timestamp = rospy.get_time()
    linear_x = data.twist.twist.linear.x
    linear_y = data.twist.twist.linear.y
    angular_z = data.twist.twist.angular.z  # Extract yaw rate

    # Update filters for x, y velocities, and yaw rate separately
    smoothed_value_x = filters[topic]['x'].update(linear_x, timestamp)
    smoothed_value_y = filters[topic]['y'].update(linear_y, timestamp)
    smoothed_value_yaw = filters[topic]['yaw'].update(angular_z, timestamp)  # Filter yaw rate

    with data_lock:
        gl_data[topic]['timestamps'].append(timestamp)
        gl_data[topic]['original_values_x'].append(linear_x)
        gl_data[topic]['smoothed_values_x'].append(smoothed_value_x)
        gl_data[topic]['original_values_y'].append(linear_y)
        gl_data[topic]['smoothed_values_y'].append(smoothed_value_y)
        gl_data[topic]['original_values_yaw'].append(angular_z)  # Store original yaw rate
        gl_data[topic]['smoothed_values_yaw'].append(smoothed_value_yaw)  # Store smoothed yaw rate

def odometry_to_transform(odometry):
    """
    Convert an Odometry message to a homogeneous transformation matrix.
    """
    # Extract position
    pos = odometry.pose.pose.position
    position = np.array([pos.x, pos.y, pos.z])
    
    # Extract orientation
    ori = odometry.pose.pose.orientation
    orientation = [ori.x, ori.y, ori.z, ori.w]
    
    # Convert quaternion to transformation matrix
    transform = tft.quaternion_matrix(orientation)
    transform[:3, 3] = position
    
    return transform

def callback_gps_position(data, topic):
    global prev_msg
    if prev_msg[topic] is not None:
        # Convert current and previous odometry to transforms
        current_transform = odometry_to_transform(data)
        prev_transform = odometry_to_transform(prev_msg[topic])
        
        # Calculate the change in transform
        transform_change = np.dot(np.linalg.inv(prev_transform), current_transform)
        
        # Extract displacement from the translation component of the change in transform
        displacement = transform_change[:3, 3]  # This is a 3D vector
        
        # Use the change in the x and y direction as the distance traveled
        distance_traveled_x = displacement[0]  # Assuming forward movement is along the x-axis
        distance_traveled_y = displacement[1]  # Lateral movement along the y-axis
        
        # Extract rotation matrix from the transform_change
        rotation_change = transform_change[:3, :3]
        
        # Convert rotation matrix to Euler angles
        euler_angles_change = tft.euler_from_matrix(rotation_change, 'sxyz')
        
        # Yaw change is the third element of euler_angles_change
        delta_yaw = euler_angles_change[2]

        # Calculate time difference to compute velocity if needed
        time_diff = (data.header.stamp - prev_msg[topic].header.stamp).to_sec()
        if time_diff > 0:  # Avoid division by zero
            linear_x = distance_traveled_x / time_diff
            linear_y = distance_traveled_y / time_diff
            angular_z = delta_yaw / time_diff
        else:
            linear_x = 0
            linear_y = 0
            angular_z = 0
    else:
        linear_x = 0
        linear_y = 0
        angular_z = 0

    # Update the global previous message for this topic
    prev_msg[topic] = data

    # Assuming timestamp is the current ROS time, adjust as necessary
    timestamp = rospy.get_time()
    
    # Update filter for x and y velocities separately and store the results
    smoothed_value_x = filters[topic]['x'].update(linear_x, timestamp)
    smoothed_value_y = filters[topic]['y'].update(linear_y, timestamp)

    # Update filter for angular_z (yaw rate) and store the result
    smoothed_value_yaw = filters[topic]['yaw'].update(angular_z, timestamp)

    # Store the results instead of directly updating the plot
    with data_lock:
        gl_data[topic]['timestamps'].append(timestamp)
        gl_data[topic]['original_values_x'].append(linear_x)
        gl_data[topic]['smoothed_values_x'].append(smoothed_value_x)
        gl_data[topic]['original_values_y'].append(linear_y)
        gl_data[topic]['smoothed_values_y'].append(smoothed_value_y)
        gl_data[topic]['original_values_yaw'].append(angular_z)  # Store original yaw rate
        gl_data[topic]['smoothed_values_yaw'].append(smoothed_value_yaw)  # Store smoothed yaw rate
    
def setup_subscribers():

    rospy.init_node('data_smoothing_node', anonymous=True)
    
    # Subscribe to /nexus/four_wheel/odom with Odometry messages
    rospy.Subscriber('/nexus/four_wheel/odom', Odometry, callback_odometry, callback_args='/nexus/four_wheel/odom')
    
    # Subscribe to /nexus/gps_position with Odometry messages
    rospy.Subscriber('/nexus/gps_position', Odometry, callback_gps_position, callback_args='/nexus/gps_position')

def plot_thread_function():
    plt.ion()
    # Create three subplots: one for x velocity, one for y velocity, and one for yaw velocity
    fig, ax = plt.subplots(3, 1, figsize=(10, 15))

    while not rospy.is_shutdown():
        with data_lock:
            # Clear existing content in each subplot
            ax[0].clear()  # X velocity plot
            ax[1].clear()  # Y velocity plot
            ax[2].clear()  # Yaw velocity plot
            
            for topic in topics:
                # Plot X velocities
                ax[0].plot(gl_data[topic]['timestamps'], gl_data[topic]['original_values_x'], label=f"{topic} Original X", alpha=0.5)
                ax[0].plot(gl_data[topic]['timestamps'], gl_data[topic]['smoothed_values_x'], label=f"{topic} Smoothed X", linestyle='--')
                
                # Plot Y velocities
                ax[1].plot(gl_data[topic]['timestamps'], gl_data[topic]['original_values_y'], label=f"{topic} Original Y", alpha=0.5)
                ax[1].plot(gl_data[topic]['timestamps'], gl_data[topic]['smoothed_values_y'], label=f"{topic} Smoothed Y", linestyle='--')
                
                # Plot Yaw velocities
                ax[2].plot(gl_data[topic]['timestamps'], gl_data[topic]['original_values_yaw'], label=f"{topic} Original Yaw", alpha=0.5)
                ax[2].plot(gl_data[topic]['timestamps'], gl_data[topic]['smoothed_values_yaw'], label=f"{topic} Smoothed Yaw", linestyle='--')

            # Set labels, titles, and legends for the X velocity subplot
            ax[0].set_xlabel('Time (s)')
            ax[0].set_ylabel('Velocity X (m/s)')
            ax[0].legend()
            ax[0].set_title('Comparison of GPS Position and Odom Data for X Velocity')

            # Set labels, titles, and legends for the Y velocity subplot
            ax[1].set_xlabel('Time (s)')
            ax[1].set_ylabel('Velocity Y (m/s)')
            ax[1].legend()
            ax[1].set_title('Comparison of GPS Position and Odom Data for Y Velocity')

            # Set labels, titles, and legends for the Yaw velocity subplot
            ax[2].set_xlabel('Time (s)')
            ax[2].set_ylabel('Yaw rate (rad/s)')
            ax[2].legend()
            ax[2].set_title('Comparison of GPS Position and Odom Data for Yaw Velocity')

        plt.pause(0.05)

if __name__ == '__main__':
    setup_subscribers()
    
    plot_thread = threading.Thread(target=plot_thread_function)
    plot_thread.start()
    
    rospy.spin()
    
    plot_thread.join()  # Optionally wait for the plot thread to finish on shutdown

