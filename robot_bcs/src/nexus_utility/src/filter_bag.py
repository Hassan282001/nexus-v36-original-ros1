#!/usr/bin/env python
import rosbag
import sys

def filter_bag(input_bag_path, output_bag_path, topics_to_include):
    """
    Filters a ROS bag file, writing out a new bag file with only the specified topics.

    :param input_bag_path: Path to the input bag file.
    :param output_bag_path: Path where the output bag file will be saved.
    :param topics_to_include: A list of topic names to include in the output bag.
    """
    try:
        with rosbag.Bag(output_bag_path, 'w') as outbag:
            for topic, msg, t in rosbag.Bag(input_bag_path).read_messages():
                if topic in topics_to_include:
                    outbag.write(topic, msg, t)
        print(f"Finished writing filtered bag to {output_bag_path}")
    except Exception as e:
        print(f"Error processing bag files: {e}")


"""
Example Command:
./filter_bag.py /path/to/your/input.bag /path/to/your/output.bag /nexus/left_overhead/measurements /nexus/mid_overhead/measurements /nexus/right_overhead/measurements /nexus/odometry/filtered /tf /tf_static /nexus/left_overhead/low_res/rgb8/compressed /nexus/mid_overhead/low_res/rgb8/compressed /nexus/right_overhead/low_res/rgb8/compressed /nexus/mid_overhead/resized/camera_info /nexus/left_overhead/resized/camera_info /nexus/right_overhead/resized/camera_info

"""


if __name__ == "__main__":
    if len(sys.argv) < 4:
        print("Usage: filter_bag.py input_bag_path output_bag_path topic1 [topic2 ...]")
        sys.exit(1)

    input_bag_path = sys.argv[1]
    output_bag_path = sys.argv[2]
    topics_to_include = sys.argv[3:]

    filter_bag(input_bag_path, output_bag_path, topics_to_include)
