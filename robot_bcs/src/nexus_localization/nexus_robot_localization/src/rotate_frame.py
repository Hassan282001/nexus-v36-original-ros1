#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Imu
import tf
import numpy as np
import tf.transformations as t

class rotateFrame():
    def __init__(self):
        self.listener = tf.TransformListener() 
        self.listener.waitForTransform("base_footprint","imu", rospy.Time(),  rospy.Duration(3.0))

        imu_to_base_trans, imu_to_base_rot = self.listener.lookupTransform("imu", "base_footprint", rospy.Time())
        self.imu_to_base = t.concatenate_matrices(t.translation_matrix(imu_to_base_trans), t.quaternion_matrix(imu_to_base_rot))
        self.base_to_imu = t.inverse_matrix(self.imu_to_base)

        self.imu_publisher = rospy.Publisher("gps/imu/rotated", Imu, queue_size=1)
        rospy.Subscriber("gps/imu", Imu, self.imuCb, queue_size=5)

    def imuCb(self, msg):
        '''
        R_fp = t.quaternion_matrix([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
        R_fb = np.dot(R_fp, self.imu_to_base)
        q_fb = t.quaternion_from_matrix(R_fb)
        
        msg_out = Imu()
        msg_out.header = msg.header
        msg_out.orientation_covariance = msg.orientation_covariance
        msg_out.header.frame_id = "base_footprint"
        msg_out.orientation.x = q_fb[0]
        msg_out.orientation.y = q_fb[1]
        msg_out.orientation.z = q_fb[2]
        msg_out.orientation.w = q_fb[3] 
        '''

        msg_out = Imu()
        msg_out.header = msg.header
        msg_out.orientation_covariance = msg.orientation_covariance
        msg_out.header.frame_id = "base_footprint"
        W_b = np.dot(self.base_to_imu, np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z, 1]))
        msg_out.angular_velocity.x = W_b[0]
        msg_out.angular_velocity.y = W_b[1]
        msg_out.angular_velocity.z = W_b[2]

        A_b = np.dot(self.base_to_imu, np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z, 1]))
        msg_out.linear_acceleration.x = A_b[0]
        msg_out.linear_acceleration.y = A_b[1]
        msg_out.linear_acceleration.z = A_b[2]
        
        self.imu_publisher.publish(msg_out)

def main():
	rospy.init_node('rotate_frame')
	rotateFrame()
	rospy.spin()
	
if __name__ == '__main__':
	main()
