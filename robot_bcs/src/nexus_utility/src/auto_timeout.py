#!/usr/bin/env python2

import rospy
import time
import argparse
from nav_msgs.msg import Odometry
import requests
import sys
import os

class TimeOut():
    def __init__(self, stack_name, dev_mode):
        self.TIME_LIMIT = 3600 #in seconds
        self.QUEUE_SIZE = 2
        self.MINIMAL_SPEED = 0.001
        self.velocity = 0
        self.stack_name = stack_name
        self.running_stack_names = []
        self.stack_id = -1

        self.odom_sub = rospy.Subscriber("/nexus/four_wheel/odom", Odometry, callback=self.odometry_callback, \
            queue_size=self.QUEUE_SIZE)
        
        if dev_mode == False : 
            self.URL = "http://85.85.85.10:9000/api/stacks"
            KEY = os.getenv('KEY')
            self.PARAMETERS = {"X-API-Key":KEY}
                        
            stacks = self.request_api("stack")
            
            for stack in stacks:
                if stack["Status"] == 1:
                    self.running_stack_names.append(stack["Name"])
                    if stack["Name"] == self.stack_name:
                        self.stack_id = stack["Id"]
                    
            if self.stack_name not in self.running_stack_names or self.stack_id == -1:
                print("Specified '{}' stack is unavailable or not running".format(self.stack_name))
                sys.exit(1)
            
    def odometry_callback(self, data):
        self.velocity = data.twist.twist.linear.x
    
    def check_velocity(self):
        if abs(self.velocity) <= self.MINIMAL_SPEED:
            start_time = time.time()
        
            while abs(self.velocity) <= self.MINIMAL_SPEED:
                delta_t = time.time() - start_time
                
                if delta_t >= self.TIME_LIMIT:
                    self.stop()
                
                time.sleep(1)
            
    def stop(self):
        print("Robot hasn't move in {} minutes".format(self.TIME_LIMIT/60))
        print("Shutting {} stack down".format(self.stack_name))
        p = requests.post(url="http://85.85.85.10:9000/api/stacks/{}/stop".format(self.stack_id), params=self.PARAMETERS)
        stacks = self.request_api(self, "stack")
        
        for stack in stacks:
            if stack["Name"] == self.stack_name:
                    if stack["Status"] == 2:
                        print("{} stack was shut down successfuly".format(self.stack_name))
                    else:
                        print("{} stack couldn't shut down correctly".format(self.stack_name))
        sys.exit(1)
        
    def request_api(self, request):
        r = requests.get(url = self.URL, headers = self.PARAMETERS)
        
        if not r.ok:
            print("Can't access {} list").format(request)
            sys.exit(1)
         
        return r.json()    

    
if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("stack", metavar='stack_name', type=str, help="Name of the stack")
    parser.add_argument("--dev", type=bool, help="Is the script being used in the developper way?", nargs="?", default=False)
    args = parser.parse_args()
    
    rospy.init_node('autostop', anonymous=True)
    
    to = TimeOut(args.stack, args.dev)
        
    while not rospy.is_shutdown():            
        to.check_velocity()
        time.sleep(1)
        