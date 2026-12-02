#!/usr/bin/env python
import rospy
import matplotlib.pyplot as plt
import threading
from nexus_msgs.msg import objectPoints, objectPoint

# Global variable to store data, now mapping topic-specific IDs to plot information
plot_data = {}
data_lock = threading.Lock()

# Assign a unique color to each topic
topic_colors = {
    '/nexus/outofframe_landmarks/left/crop': 'red',
    '/nexus/outofframe_landmarks/mid/crop': 'blue',
    '/nexus/outofframe_landmarks/right/crop': 'green',
}

def plot_points():
    plt.ion()
    fig, ax = plt.subplots()
    while not rospy.is_shutdown():
        with data_lock:
            ax.clear()
            ax.set_xlim(-2, 2)  # Adjust based on expected range
            ax.set_ylim(-1.5, 1.5)  # Adjust based on expected range
            
            for (topic_id, id), (base_x, base_y, color) in plot_data.items():
                ax.scatter(base_x, base_y, color=color, s=10)
                ax.text(base_x, base_y, f"{id}", color=color, fontsize=9)
            
            ax.set_xlabel('Base[0]')
            ax.set_ylabel('Base[1]')
            ax.set_title('Plot of Object Points based on Base Field')
            plt.draw()
        
        plt.pause(0.05)

def callback(msg, callback_args):
    global plot_data
    topic, color = callback_args
    current_ids = set()

    with data_lock:
        for point in msg.boxes:
            if len(point.base) >= 2:  # Ensure there are at least 2 elements in base[]
                base_x = point.base[0]
                base_y = point.base[1]
                # Create a unique key for each point combining topic and ID
                key = (topic, point.id)
                current_ids.add(point.id)
                # Update existing points or add new points
                plot_data[key] = (base_x, base_y, color)
        
        # Remove points not present in the current message
        keys_to_remove = [key for key in plot_data if key[0] == topic and key[1] not in current_ids]
        for key in keys_to_remove:
            del plot_data[key]

def listener():
    rospy.init_node('object_points_plotter', anonymous=True)
    topics = [
        '/nexus/outofframe_landmarks/left/crop',
        '/nexus/outofframe_landmarks/mid/crop',
        '/nexus/outofframe_landmarks/right/crop',
    ]
    for topic in topics:
        color = topic_colors[topic]  # Get the color assigned to the topic
        rospy.Subscriber(topic, objectPoints, callback, (topic, color))
    
    plot_thread = threading.Thread(target=plot_points)
    plot_thread.start()

    rospy.spin()

if __name__ == '__main__':
    listener()
