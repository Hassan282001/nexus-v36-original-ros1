#!/usr/bin/env python

import rosbag

def parse_bagfile(bagfile_path, topic_name, output_file_path):
    with rosbag.Bag(bagfile_path, 'r') as bag:
        for topic, msg, t in bag.read_messages(topics=[topic_name]):
            # Assuming the first message is what you are interested in
            with open(output_file_path, 'w') as f:
                for box in msg.boxes:
                    base = box.base
                    f.write(f'b {base[0]} {base[1]} {base[2]}\n')
            break  # Exit after reading the first message

if __name__ == '__main__':
    bagfile_path = '/home/jad/Downloads/col.bag'  # Replace with your actual bag file path
    topic_name = '/nexus/landmarks/right/weed'
    output_file_path = 'right_weed_points.txt'
    parse_bagfile(bagfile_path, topic_name, output_file_path)
