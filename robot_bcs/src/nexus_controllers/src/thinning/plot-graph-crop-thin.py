#!/usr/bin/env python
import rospy
import matplotlib.pyplot as plt
import threading
import message_filters
from nexus_msgs.msg import objectPoints

# Global variable to store data
plot_data = {'left': [], 'mid': [], 'right': []}
data_lock = threading.Lock()

def plot_lines(screen_width, screen_height):
    global plot_data
    plt.ion()
    fig, ax = plt.subplots()

    # Calculate window size and position dynamically
    window_width = 640
    window_height = 480

    x_offset = (screen_width - window_width) // 2
    y_offset = (screen_height - window_height) // 2 if screen_height > window_height else 100

    # Position window based on calculated offsets
    manager = plt.get_current_fig_manager()
    manager.window.geometry(f'{window_width}x{window_height}+{x_offset}+{y_offset}')

    while not rospy.is_shutdown():
        with data_lock:
            ax.clear()
            ax.set_xlim(-2, 2)
            ax.set_ylim(-0.8, 0.8)

            # Iterate over positions and plot accordingly
            for pos in ['left', 'mid', 'right']:
                for x_values, y_values, ids, is_target, in_outofframe in plot_data[pos]:
                    # Define colors based on position
                    if pos == 'left':
                        color_normal = 'lightcoral'  # Faint red
                        color_outframe = 'red'  # Strong red
                    elif pos == 'mid':
                        color_normal = 'lightblue'  # Faint blue
                        color_outframe = 'blue'  # Strong blue
                    elif pos == 'right':
                        color_normal = 'lightgreen'  # Faint green
                        color_outframe = 'green'  # Strong green

                    # Plot points not in outofframe
                    ax.scatter(
                        [x for x, in_frame in zip(x_values, in_outofframe) if not in_frame],
                        [y for y, in_frame in zip(y_values, in_outofframe) if not in_frame],
                        color=color_normal, s=10)

                    # Plot points in outofframe in a different color
                    ax.scatter(
                        [x for x, in_frame in zip(x_values, in_outofframe) if in_frame],
                        [y for y, in_frame in zip(y_values, in_outofframe) if in_frame],
                        color=color_outframe, s=10)
         
                    # Add text and circle for targets
                    for i in range(len(x_values)):
                        ax.text(x_values[i], y_values[i], str(ids[i]), color='black', fontsize=9)
                        if is_target[i]:
                            ax.add_patch(plt.Circle((x_values[i], y_values[i]), 0.04, color=color_outframe, fill=False))
            
            ax.set_xlabel('Base[0]')
            ax.set_ylabel('Base[1]')
            ax.set_title('Plot of Object Points')
            plt.draw()
        
        plt.pause(0.05)

def callback_left(landmark_msg, crop_target_msg, outofframe_msg):
    global plot_data

    temp_data = []
    x_values = [point.base[0] for point in landmark_msg.boxes]
    y_values = [point.base[1] for point in landmark_msg.boxes]
    ids = [point.id for point in landmark_msg.boxes]
    is_target = [any(point.id == target.id for target in crop_target_msg.boxes) for point in landmark_msg.boxes]
    in_outofframe = [any(point.id == outframe.id for outframe in outofframe_msg.boxes) for point in landmark_msg.boxes]

    temp_data.append((x_values, y_values, ids, is_target, in_outofframe))

    with data_lock:
        plot_data['left'] = temp_data  # Assume processed_data is structured appropriately


def callback_mid(landmark_msg, crop_target_msg, outofframe_msg):
    global plot_data

    temp_data = []
    x_values = [point.base[0] for point in landmark_msg.boxes]
    y_values = [point.base[1] for point in landmark_msg.boxes]
    ids = [point.id for point in landmark_msg.boxes]
    is_target = [any(point.id == target.id for target in crop_target_msg.boxes) for point in landmark_msg.boxes]
    in_outofframe = [any(point.id == outframe.id for outframe in outofframe_msg.boxes) for point in landmark_msg.boxes]

    temp_data.append((x_values, y_values, ids, is_target, in_outofframe))

    with data_lock:
        plot_data['mid'] = temp_data  # Assume processed_data is structured appropriately


def callback_right(landmark_msg, crop_target_msg, outofframe_msg):
    global plot_data

    temp_data = []
    x_values = [point.base[0] for point in landmark_msg.boxes]
    y_values = [point.base[1] for point in landmark_msg.boxes]
    ids = [point.id for point in landmark_msg.boxes]
    is_target = [any(point.id == target.id for target in crop_target_msg.boxes) for point in landmark_msg.boxes]
    in_outofframe = [any(point.id == outframe.id for outframe in outofframe_msg.boxes) for point in landmark_msg.boxes]

    temp_data.append((x_values, y_values, ids, is_target, in_outofframe))

    with data_lock:
        plot_data['right'] = temp_data  # Assume processed_data is structured appropriately


def get_screen_resolution():
    import tkinter as tk
    root = tk.Tk()
    width = root.winfo_screenwidth()
    height = root.winfo_screenheight()
    root.destroy()
    return width, height

def listener():
    rospy.init_node('line_plotter', anonymous=True)

    mid_landmark_sub = message_filters.Subscriber('mid_landmark_topic', objectPoints)
    mid_crop_targets_sub = message_filters.Subscriber('mid_crop_targets_topic', objectPoints)
    mid_outofframe_sub = message_filters.Subscriber('mid_outofframe_topic', objectPoints)
    
    mid_ts = message_filters.TimeSynchronizer([mid_landmark_sub, mid_crop_targets_sub, mid_outofframe_sub], 10)
    mid_ts.registerCallback(callback_mid)
    
    left_landmark_sub = message_filters.Subscriber('left_landmark_topic', objectPoints)
    left_crop_targets_sub = message_filters.Subscriber('left_crop_targets_topic', objectPoints)
    left_outofframe_sub = message_filters.Subscriber('left_outofframe_topic', objectPoints)
    
    left_ts = message_filters.TimeSynchronizer([left_landmark_sub, left_crop_targets_sub, left_outofframe_sub], 10)
    left_ts.registerCallback(callback_left)
    
    right_landmark_sub = message_filters.Subscriber('right_landmark_topic', objectPoints)
    right_crop_targets_sub = message_filters.Subscriber('right_crop_targets_topic', objectPoints)
    right_outofframe_sub = message_filters.Subscriber('right_outofframe_topic', objectPoints)
    
    right_ts = message_filters.TimeSynchronizer([right_landmark_sub, right_crop_targets_sub, right_outofframe_sub], 10)
    right_ts.registerCallback(callback_right)
    
    screen_width, screen_height = get_screen_resolution()

    plot_thread = threading.Thread(target=plot_lines, args=(screen_width, screen_height))
    plot_thread.start()

    rospy.spin()

if __name__ == '__main__':
    listener()
