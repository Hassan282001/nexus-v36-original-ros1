#!/usr/bin/env python
import rospy
import subprocess
import os

def main():
	rospy.init_node('preparing_gps')
	cmd1 = "socat pty,link=/tmp/virtualcom0,raw tcp:85.85.85.31:55555"
	process1 = subprocess.Popen(cmd1, shell=True, stdout=subprocess.PIPE)
	cmd2 = "socat pty,link=/tmp/virtualcom1,raw tcp:85.85.85.32:55555"
	process2 = subprocess.Popen(cmd2, shell=True, stdout=subprocess.PIPE)
	process1.wait()
	process2.wait()
	
if __name__ == '__main__':
	main()