import rosbag
import argparse
import cv_bridge
import os

parser = argparse.ArgumentParser("")
parser.add_argument("--bag_in", required=True, type=str)
parser.add_argument("--topic", required=True, type=str)

args = parser.parse_args()
topic_in = args.topic
bag_in = args.bag_in

bag_out = os.path.dirname(bag_in)
newname = os.path.basename(bag_in).split('.')[0] + "_raw.bag"

bag_out = os.path.join(bag_out, newname)
bag_out = rosbag.Bag(bag_out, 'w')

bag = rosbag.Bag(bag_in)
for topic, msg, t in bag.read_messages():
    
    if topic == topic_in:
        print (topic)
    print (t)
    bag_out.write(topic, msg)

bag.close()
bag_out.close()