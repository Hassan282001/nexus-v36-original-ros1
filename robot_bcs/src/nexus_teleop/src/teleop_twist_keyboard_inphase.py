#!/usr/bin/env python

from __future__ import print_function

import threading

import roslib; roslib.load_manifest('teleop_twist_keyboard')
import rospy

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

import sys, select, termios, tty

from nexus_base_controller.msg import inPhaseCommand

msg = """
Reading from the keyboard  and Publishing to Twist!
---------------------------
Moving around:
   u    i    o
   j    k    l
   m    ,    .

t : up (+z)
b : down (-z)

anything else : stop

q/z : increase/decrease max speeds by 10%, steering angle by 0.03
w/x : increase/decrease only linear speed by 10%, steering angle by 0.03
e/c : increase/decrease only angular speed by 10%, steering angle by 0.03

CTRL-C to quit
"""

class PublishThread(threading.Thread):
    def __init__(self, rate):
        super(PublishThread, self).__init__()
        self.publisher = rospy.Publisher('cmd_inphase', inPhaseCommand, queue_size = 1)
        self.x = 0.0
        self.th = 0.0
        self.w = 0.0
        self.speed = 0.0
        self.steer_angle = 0.0
        self.turn = 0.0
        self.condition = threading.Condition()
        self.done = False

        # Set timeout to None if rate is 0 (causes new_message to wait forever
        # for new data to publish)
        if rate != 0.0:
            self.timeout = 1.0 / rate
        else:
            self.timeout = None

        self.start()

    def wait_for_subscribers(self):
        i = 0
        print (self.publisher.get_num_connections())
        while not rospy.is_shutdown() and self.publisher.get_num_connections() == 0:
            if i == 4:
                print("Waiting for subscriber to connect to {}".format(self.publisher.name))
            rospy.sleep(0.5)
            i += 1
            i = i % 5
        if rospy.is_shutdown():
            raise Exception("Got shutdown request before subscribers connected")

    def update(self, x, th, w, speed, steer_angle, turn):
        self.condition.acquire()
        self.x = x
        self.th = th
        self.w = w
        self.speed = speed
        self.turn = turn
        self.steer_angle = steer_angle
        # Notify publish thread that we have a new message.
        self.condition.notify()
        self.condition.release()

    def stop(self):
        self.done = True
        self.update(0, 0, 0, 0, 0, 0)
        self.join()

    def run(self):
        cmd = inPhaseCommand()
        while not self.done:
            self.condition.acquire()
            # Wait for a new message or timeout.
            self.condition.wait(self.timeout)

            cmd.speed_x = self.x*self.speed
            cmd.steering_angle = self.th*self.steer_angle
            cmd.spin_speed = self.w*self.turn

            self.condition.release()

            # Publish.
            self.publisher.publish(cmd)

        # Publish stop message when thread exits.
        cmd.speed_x = 0
        cmd.steering_angle = 0
        cmd.spin_speed = 0

        self.publisher.publish(cmd)

class PublishLockStatus(threading.Thread):
    def __init__(self):
        super(PublishLockStatus, self).__init__()
        # print("PublishLockStatus")
        rospy.on_shutdown(self.stop)
        # print("REGISTERED Shutdown request")
        self.done = False
        self.lock_flag= False
        self.keyboard_lock= rospy.Publisher("key_lock", Bool, queue_size=1)
        self.start()

    def run(self):
        try:
            r= rospy.Rate(10)
            self.lock_flag= True
            while not self.done:
                self.keyboard_lock.publish(self.lock_flag)
                r.sleep()
        except rospy.ROSInterruptException:
            pass

    def stop(self):
        self.done= True
        self.lock_flag= False
        # for ind in range(10):
        #     self.keyboard_lock.publish(self.lock_flag)
        try:
            r= rospy.Rate(10)
            for ind in range(10):
                self.keyboard_lock.publish(self.lock_flag)
                r.sleep()
        except rospy.ROSInterruptException:
            pass
        self.join()
        # if not self.isAlive(): 
        #     print('PublishLockStatus thread killed') 

class NexusTeleop():
    def __init__(self):
        self.moveBindings = {
                'i':(1,0,0),
                'o':(1,-1,0),
                'u':(1,1,0),

                'j':(0,0,1),
                'k':(0,0,0),
                'l':(0,0,-1),
        
                'm':(-1,-1,0),
                ',':(-1,0,0),
                '.':(-1,1,0),
            }

        self.speedBindings={
                'q':(1.1, 0.03, 1.1),
                'z':(.9, -0.03, .9),
                'w':(1.1, 0.0, 1),
                'x':(.9, 0.0, 1),
                'e':(1, 0.03, 1.1),
                'c':(1, -0.03, .9),
            }
            
        self.settings = None
        self.execute_cli()
    
    def execute_cli(self):
        
        self.settings = termios.tcgetattr(sys.stdin)
        speed = rospy.get_param("~speed", 0.05)
        steer_angle = 0.1
        turn = rospy.get_param("~spin_speed", 0.05)

        repeat = rospy.get_param("~repeat_rate", 0.0)
        key_timeout = rospy.get_param("~key_timeout", 0.0)
        if key_timeout == 0.0:
            key_timeout = None
        
        pub_thread = PublishThread(repeat)
        pub_status_thread= PublishLockStatus()
        
        max_steer_angle = 0.3
        x = 0
        th = 0
        w = 0
        status = 0
        try:
            pub_thread.wait_for_subscribers()
            pub_thread.update(x, th, w, speed, steer_angle, turn)

            print(msg)
            print(self.vels(speed,steer_angle,turn))
            while(1):
                key = self.getKey(key_timeout)
                if key in self.moveBindings.keys():
                    x = self.moveBindings[key][0]
                    th = self.moveBindings[key][1]
                    w = self.moveBindings[key][2]
                    
                elif key in self.speedBindings.keys():
                    speed = speed * self.speedBindings[key][0]
                    steer_angle = steer_angle + self.speedBindings[key][1]
                    turn = turn * self.speedBindings[key][2]
                    
                    if steer_angle > max_steer_angle:
                        steer_angle = max_steer_angle
                    if steer_angle < -max_steer_angle:
                        steer_angle = -max_steer_angle
                        
                    print(self.vels(speed,steer_angle,turn))
                    if (status == 14):
                        print(msg)
                    status = (status + 1) % 15
                else:
                    # Skip updating cmd_vel if key timeout and robot already
                    # stopped.
                    if key == '' and x == 0 and th == 0:
                        continue
                    x = 0
                    th = 0
                    if (key == '\x03'):
                        break
                
                printd = dict()
                printd["x"] = x
                printd["th"] = th
                printd["w"] = w
                printd["speed"] = speed
                printd["steer_angle"] = steer_angle
                printd["turn"] = turn

                pub_thread.update(x, th, w, speed, steer_angle, turn)

        except Exception as e:
            print(e)

        finally:
            # print("FINALLY BLOCK")
            pub_status_thread.stop()
            pub_thread.stop()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            return

    def getKey(self, key_timeout):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], key_timeout)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key.lower()

    def vels(self, speed, steer_angle, turn):
        return "currently:\tspeed %s\tsteer_angle %s\tturn %s " % (speed,steer_angle, turn)

def main():
    rospy.init_node('teleop_twist_keyboard')
    NexusTeleop()

if __name__=="__main__":
    main()
