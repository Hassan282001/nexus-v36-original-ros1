#!/usr/bin/env python

from __future__ import print_function

import threading

import roslib; roslib.load_manifest('teleop_twist_keyboard')
import rospy

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool,SetBoolRequest

import sys, select, termios, tty

from nexus_python_common.piksi_handler import PiksiHandler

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

q/z : increase/decrease max speeds by 10%
w/x : increase/decrease only linear speed by 10%
e/c : increase/decrease only angular speed by 10%

CTRL-C to quit
"""

class PublishThread(threading.Thread):
    def __init__(self, rate):
        super(PublishThread, self).__init__()
        self.publisher = rospy.Publisher('cmd_vel', Twist, queue_size = 1)
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.th = 0.0
        self.speed = 0.0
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
        while not rospy.is_shutdown() and self.publisher.get_num_connections() == 0:
            if i == 4:
                print("Waiting for subscriber to connect to {}".format(self.publisher.name))
            rospy.sleep(0.5)
            i += 1
            i = i % 5
        if rospy.is_shutdown():
            raise Exception("Got shutdown request before subscribers connected")

    def update(self, x, y, z, th, speed, turn):
        self.condition.acquire()
        self.x = x
        self.y = y
        self.z = z
        self.th = th
        self.speed = speed
        self.turn = turn
        # Notify publish thread that we have a new message.
        self.condition.notify()
        self.condition.release()

    def stop(self):
        self.done = True
        self.update(0, 0, 0, 0, 0, 0)
        self.join()

    def run(self):
        twist = Twist()
        while not self.done:
            self.condition.acquire()
            # Wait for a new message or timeout.
            self.condition.wait(self.timeout)

            # Copy state into twist message.
            twist.linear.x = self.x * self.speed
            twist.linear.y = self.y * self.speed
            twist.linear.z = self.z * self.speed
            twist.angular.x = 0
            twist.angular.y = 0
            twist.angular.z = self.th * self.turn

            self.condition.release()

            # Publish.
            self.publisher.publish(twist)

        # Publish stop message when thread exits.
        twist.linear.x = 0
        twist.linear.y = 0
        twist.linear.z = 0
        twist.angular.x = 0
        twist.angular.y = 0
        twist.angular.z = 0
        self.publisher.publish(twist)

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

class PublishOutphase(threading.Thread):
    def __init__(self):
        super(PublishOutphase, self).__init__()
        rospy.on_shutdown(self.stop)
        self.done = False
        self.lock_flag= False
        self.outphase_pub= rospy.Publisher("outphase_steering", Bool, queue_size=1)
        self.start()

    def run(self):
        try:
            r= rospy.Rate(10)
            self.lock_flag= True
            while not self.done:
                self.outphase_pub.publish(self.lock_flag)
                r.sleep()
        except rospy.ROSInterruptException:
            pass

    def stop(self):
        self.done= True
        self.lock_flag= False
        try:
            r= rospy.Rate(10)
            for _ in range(10):
                self.outphase_pub.publish(self.lock_flag)
                r.sleep()
        except rospy.ROSInterruptException:
            pass
        self.join()

class NexusTeleop():
    def __init__(self):
        self.ph = PiksiHandler(ip="85.85.85.60")

        self.moveBindings = {
                'i':(1,0,0,0),
                'o':(1,0,0,-1),
                'j':(0,0,0,1),
                'l':(0,0,0,-1),
                'u':(1,0,0,1),
                ',':(-1,0,0,0),
                '.':(-1,0,0,1),
                'm':(-1,0,0,-1),
                't':(0,0,1,0),
                'b':(0,0,-1,0),
            }

        self.speedBindings={
                'q':(1.1, 1.1),
                'z':(0.9, 0.9),
                'w':(1.1, 1),
                'x':(0.9, 1),
                'e':(1, 1.1),
                'c':(1, 0.9),
            }
            
        self.settings = None
        self.execute_cli()

    def robot_is_inside(self):
        data = self.ph.get_llh_data()
        if data:
            return data.lat == 0 and data.lon == 0
        else:
            return True
    
    def execute_cli(self):
        self.settings = termios.tcgetattr(sys.stdin)

        speed = rospy.get_param("~speed", 0.05)
        turn = rospy.get_param("~turn", 0.05)
        repeat = rospy.get_param("~repeat_rate", 0.0)
        key_timeout = rospy.get_param("~key_timeout", 0.0)
        if key_timeout == 0.0:
            key_timeout = None

        pub_thread = PublishThread(repeat)
        pub_status_thread= PublishLockStatus()
        pub_outphase_thread = PublishOutphase()
        estop_service = rospy.ServiceProxy("/nexus/e_stop",SetBool)

        x = 0
        y = 0
        z = 0
        th = 0
        status = 0

        try:
            pub_thread.wait_for_subscribers()
            pub_thread.update(x, y, z, th, speed, turn)

            print(msg)
            print(self.vels(speed,turn))
            while(1):
                key = self.getKey(key_timeout)
                if key in self.moveBindings.keys():
                    x = self.moveBindings[key][0]
                    y = self.moveBindings[key][1]
                    z = self.moveBindings[key][2]
                    th = self.moveBindings[key][3]
                    if key in ['j', 'l'] and turn > 0.05:
                        if self.robot_is_inside():
                            turn = 0.05
                            print(f"The robot is currently inside, resetting the angular speed to {turn}")   
                            print(self.vels(speed,turn))
                elif key == 'r' and (speed > rospy.get_param("~speed", 0.05) or turn > rospy.get_param("~turn", 0.05)):
                    speed = rospy.get_param("~speed", 0.05)
                    turn = rospy.get_param("~turn", 0.05)
                    print(self.vels(speed,turn))
                elif key in self.speedBindings.keys():
                    x = 0
                    y = 0
                    z = 0
                    th = 0
                    speed = speed * self.speedBindings[key][0]
                    turn = turn * self.speedBindings[key][1]
                    print(self.vels(speed,turn))
                    if (status == 14):
                        print(msg)
                    status = (status + 1) % 15
                elif key == ' ' :
                    emsg = SetBoolRequest()
                    emsg.data = True
                    estop_service.call(emsg)
                    r = rospy.Rate(0.5) # sleep 2 second
                    r.sleep()
                    emsg.data = False 
                    estop_service.call(emsg)
                else:
                    # Skip updating cmd_vel if key timeout and robot already
                    # stopped.
                    if key == '' and x == 0 and y == 0 and z == 0 and th == 0:
                        continue
                    x = 0
                    y = 0
                    z = 0
                    th = 0
                    if (key == '\x03'):
                        break

                pub_thread.update(x, y, z, th, speed, turn)

        except Exception as e:
            print(e)

        finally:
            # print("FINALLY BLOCK")
            pub_status_thread.stop()
            pub_thread.stop()
            pub_outphase_thread.stop()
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

    def vels(self, speed, turn):
        return "currently:\tspeed %s\tturn %s " % (speed,turn)

def main():
    rospy.init_node('teleop_twist_keyboard')
    NexusTeleop()

if __name__=="__main__":
    main()
