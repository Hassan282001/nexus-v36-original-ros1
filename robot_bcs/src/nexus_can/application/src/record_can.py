#!/usr/bin/env python
import rospy
import subprocess
import os
from datetime import datetime


def main():
    rospy.init_node('recording_can')
    # datetime object containing current date and time
    now = datetime.now()

    parent_folder = rospy.get_param("~folder", "")
    # dd/mm/YY H:M:S
    dt_string = now.strftime("%d-%m-%Y-%H:%M:%S")
    filepath = os.path.join(parent_folder, dt_string)
    cmd1 = "candump canfast > " + filepath + ".log &"
    print (cmd1)
    process1 = subprocess.Popen(cmd1, shell=True, stdout=subprocess.PIPE)
    process1.wait()

if __name__ == '__main__':
    main()