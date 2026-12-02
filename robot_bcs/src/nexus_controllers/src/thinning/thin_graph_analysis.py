#!/usr/bin/env python
import rospy
from nexus_msgs.msg import objectPoints  # Adjust with your actual message types
import numpy as np
from std_msgs.msg import Header
import rosbag
from message_filters import ApproximateTimeSynchronizer, TimeSynchronizer, Subscriber
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge, CvBridgeError
import cv2
from graph_analysis import thinning
import time  # Make sure to import the time module
from nexus_controllers.srv import SetThinningParameters, SetThinningParametersResponse

class Thinner:
    def __init__(self, thin_distance, minimum_distance, inter_row_distance):
        self.state = {}
        self.processed = {}

        assert (minimum_distance <= thin_distance)

        self.thin_distance = thin_distance
        self.thin_distance_sq = self.thin_distance ** 2

        self.minimum_distance = minimum_distance
        self.minimum_distance_sq = self.minimum_distance ** 2

        self.inter_row_distance = inter_row_distance
        self.inter_row_distance_sq = self.inter_row_distance ** 2

        self.header = Header()

        # Initialize the service server
        self.param_service = rospy.Service('crop_thin_service', SetThinningParameters, self.handle_set_parameters)

        # Initialize ROS publisher
        self.publisher = rospy.Publisher('filtered_object_points_topic', objectPoints, queue_size=10)
        self.bridge = CvBridge()

    def handle_set_parameters(self, req):
        # Update parameters from the request
        self.thin_distance = req.thin_distance
        self.minimum_distance = req.minimum_distance
        self.inter_row_distance = req.inter_row_distance
        self.thin_distance_sq = self.thin_distance ** 2
        self.minimum_distance_sq = self.minimum_distance ** 2
        self.inter_row_distance_sq = self.inter_row_distance ** 2
        
        return SetThinningParametersResponse(success=True, message="Parameters updated successfully.")

    def filter_state(self, incoming_landmark_ids):
        # Filter self.state and self.processed to keep only entries present in incoming_landmark_ids
        self.state = {point_id: state for point_id, state in self.state.items() if point_id in incoming_landmark_ids}
        self.processed = {point_id: processed for point_id, processed in self.processed.items() if point_id in incoming_landmark_ids}
        
        # Update self.state and self.processed for all incoming IDs and track newly added IDs
        for id in incoming_landmark_ids:
            self.state.setdefault(id, False)
            self.processed.setdefault(id, False)
        
    def process(self, sorted_objects, incoming_outofframe_ids):
        # Check if sorted_line is empty
        if not sorted_objects:
            return  # Exit the method if there are no points
        # Capture start time
        #start_time = time.time()
        
        thinning(sorted_objects, incoming_outofframe_ids, self.state, self.processed, self.thin_distance, self.thin_distance_sq, self.inter_row_distance, self.minimum_distance_sq)

        # Capture end time
        #end_time = time.time()

        # Calculate execution time in milliseconds
        #execution_time_ms = (end_time - start_time) * 1000  # Convert from seconds to milliseconds

        # Print or return the execution time in milliseconds
        #print(f"Thinning execution time: {execution_time_ms} milliseconds")
        # Or, if you prefer to use the execution time in code, you might return it or store it


    def process_crops_and_image(self, landmark_msg, outofframe_msg, image_msg, association_msg):
        self.header = landmark_msg.header
        
        incoming_landmark_ids = [p.id for p in landmark_msg.boxes]

        # Filter and update the state based on the incoming message
        self.filter_state(incoming_landmark_ids)

        filtered_points = objectPoints()
        filtered_points.header = self.header

        # Sort line based on base[0]
        sorted_objects = sorted(landmark_msg.boxes, key=lambda p: p.base[0] if len(p.base) >= 1 else float('inf'))
        incoming_outofframe_ids = [p.id for p in outofframe_msg.boxes]

        self.process(sorted_objects, incoming_outofframe_ids)

        for point in sorted_objects:
            # Check if the point's state is True
            if self.state.get(point.id, False):
                # Copy the object to filtered_points
                filtered_points.boxes.append(point)
                
        self.publisher.publish(filtered_points)

        # Convert ROS image message to OpenCV image
        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(image_msg, "bgr8")
        except CvBridgeError as e:
            rospy.logerr("CvBridge Error: {0}".format(e))
            return

        # Extract IDs from association_msg for easy lookup
        association_ids = set(point.id for point in association_msg.boxes)

        # Draw circles on the image for each filtered point
        for point in filtered_points.boxes:
            u, v = int(point.u), int(point.v)
            if point.id in association_ids:
                # Annotate the image for associated points
                cv2.circle(cv_image, (u, v), 10, (255, 0, 0), 2)  # Use a different color, e.g., blue, to indicate association
                # Optionally add text annotation with the ID or other marker
                cv2.putText(cv_image, str(point.id), (u, v - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)

        # Convert OpenCV image back to ROS image message
        try:
            new_image_msg = self.bridge.cv2_to_compressed_imgmsg(cv_image)
        except CvBridgeError as e:
            rospy.logerr("CvBridge Error: {0}".format(e))
            return

        self.image_publisher.publish(new_image_msg)

    def process_crops(self, landmark_msg, outofframe_msg):
        
        self.header = landmark_msg.header
        
        incoming_landmark_ids = [p.id for p in landmark_msg.boxes]
        incoming_outofframe_ids = [p.id for p in outofframe_msg.boxes]
        
        # Filter and update the state based on the incoming message
        self.filter_state(incoming_landmark_ids)

        filtered_points = objectPoints()
        filtered_points.header = self.header

        # Sort line based on base[0]
        sorted_objects = sorted(landmark_msg.boxes, key=lambda p: p.base[0] if len(p.base) >= 1 else float('inf'))

        self.process(sorted_objects, incoming_outofframe_ids)

        for point in sorted_objects:
            # Check if the point's state is True
            if self.state.get(point.id, False):
                # Copy the object to filtered_points
                filtered_points.boxes.append(point)
                
        self.publisher.publish(filtered_points)

def read_and_process_messages(bag_file_path, landmark_topic_name, outofframe_topic_name, thinner):
    with rosbag.Bag(bag_file_path, 'r') as bag:
        # Dictionaries to store messages by their header timestamps
        landmark_msgs = {}
        outofframe_msgs = {}
        
        # Read landmark messages and store them by their header timestamp
        for _, msg, t in bag.read_messages(topics=[landmark_topic_name]):
            header_stamp = msg.header.stamp
            landmark_msgs[header_stamp] = msg
        
        # Read out-of-frame messages and store them by their header timestamp
        for _, msg, t in bag.read_messages(topics=[outofframe_topic_name]):
            header_stamp = msg.header.stamp
            outofframe_msgs[header_stamp] = msg
        
        # Process pairs of messages with matching header timestamps
        for header_stamp, landmark_msg in landmark_msgs.items():
            outofframe_msg = outofframe_msgs.get(header_stamp)
            if outofframe_msg is not None:
                thinner.process_crops(landmark_msg, outofframe_msg)
                print("Processed a pair of messages at header timestamp: {}".format(header_stamp))
                
                # Block the loop waiting for user input to proceed
                input("Press Enter to continue to the next pair of messages...")
            else:
                print("No matching out-of-frame message for header timestamp: {}".format(header_stamp))

def callback(msg, thinner):
    thinner.process_crops(msg)
    
def main():
    rospy.init_node('thinner_node')
    read_from_bag = rospy.get_param('~read_from_bag_file', False)

    thin_distance = rospy.get_param("~thin_distance", 0.2)
    minimum_distance = rospy.get_param("~minimum_distance", 0.2)
    inter_row_distance = rospy.get_param("~inter_row_distance", 0.1)

    image_mode = rospy.get_param("~image_mode", False)
    thinner = Thinner(thin_distance, minimum_distance, inter_row_distance)

    if image_mode:
        # Initialize publishers
        thinner.image_publisher = rospy.Publisher('republished_image_topic', CompressedImage, queue_size=10)
        
        # Setup subscribers using message_filters
        landmark_sub = Subscriber('landmark_topic', objectPoints)
        outofframe_sub = Subscriber('outofframe_topic', objectPoints)
        image_sub = Subscriber('image_topic', CompressedImage)
        association_sub = Subscriber('association_topic', objectPoints)

        # ApproximateTimeSynchronizer to synchronize topics
        ats = TimeSynchronizer([landmark_sub, outofframe_sub, image_sub, association_sub], queue_size=10)
        ats.registerCallback(thinner.process_crops_and_image)
        rospy.spin()
    else:
        if read_from_bag:
            print("Processing messages from bag file...")
            bag_file_path = rospy.get_param('~bag_file_path', 'default_bagfile.bag')
            landmark_topic_name = rospy.get_param('~landmark_topic_name', 'landmark_topic')
            outofframe_topic_name = rospy.get_param('~outofframe_topic_name', 'outofframe_topic')
            read_and_process_messages(bag_file_path, landmark_topic_name, thinner)

        else:   

            landmark_sub = Subscriber('landmark_topic', objectPoints)
            outofframe_sub = Subscriber('outofframe_topic', objectPoints)

            # ApproximateTimeSynchronizer to synchronize topics
            ats = TimeSynchronizer([landmark_sub, outofframe_sub], queue_size=10)
            ats.registerCallback(thinner.process_crops)
            rospy.spin()
            

if __name__ == '__main__':
    main()
