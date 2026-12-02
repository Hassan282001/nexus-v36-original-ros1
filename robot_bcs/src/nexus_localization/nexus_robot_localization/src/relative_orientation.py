#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Imu
import tf
import numpy as np

def inverse_matrix(matrix):
    inverse = np.zeros((4,4), dtype=np.float32)
    inverse[:3, :3] = np.transpose(matrix[:3, :3])
    inverse[:, 3] = matrix[:, 3]
    inverse[3,3] = 1
    return inverse

class relativeOrientation():
    def __init__(self):
        self.imu_publisher = rospy.Publisher("imu_out", Imu, queue_size=1)
        self.first = True
        rospy.Subscriber("imu_topic", Imu, self.imuCb, queue_size=5)

    def imuCb(self, msg):
        msg_out = Imu()
        msg_out.header = msg.header
        msg_out.orientation_covariance = [0.04, 0, 0, 0, 0.04, 0, 0, 0, 0.04]
        msg_out.header.frame_id = "base_footprint"
        msg_out.orientation.x = msg.orientation.x
        msg_out.orientation.y = msg.orientation.y
        msg_out.orientation.z = msg.orientation.z
        msg_out.orientation.w = msg.orientation.w 
        
        if self.first:
            self.first_matrix = tf.transformations.quaternion_matrix([msg_out.orientation.x, msg_out.orientation.y, msg_out.orientation.z, msg_out.orientation.w])
            self.first = False
        else:
            current_matrix = tf.transformations.quaternion_matrix([msg_out.orientation.x, msg_out.orientation.y, msg_out.orientation.z, msg_out.orientation.w])
            transformed_matrix = np.dot(inverse_matrix(self.first_matrix), current_matrix)

            quat = tf.transformations.quaternion_from_matrix(transformed_matrix)
            msg_out.orientation.x = quat[0]
            msg_out.orientation.y = quat[1]
            msg_out.orientation.z = quat[2]
            msg_out.orientation.w = quat[3]
            self.imu_publisher.publish(msg_out)

def main():
	rospy.init_node('relative_orientation')
	relativeOrientation()
	rospy.spin()
	
if __name__ == '__main__':
	main()
