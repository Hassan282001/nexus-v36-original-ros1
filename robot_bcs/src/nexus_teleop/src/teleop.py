#!/usr/bin/env python3

from __future__ import print_function

import threading

import roslib; roslib.load_manifest('teleop_twist_keyboard')
import rospy

from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, SetBoolRequest

import os
import sys
import tty
import select
import termios

from nexus_python_common.piksi_handler import PiksiHandler

msg_outphase = """
4 WHEEL STEERING

---------------------------
Moving around:
   u    i    o
   j    k    l
   m    ,    .

anything else : stop

q/z : increase/decrease max speeds by 0.05
w/x : increase/decrease only linear speed by 0.05
e/c : increase/decrease only angular speed by 0.05

CTRL-C to quit
"""

msg_inphase = """
CAR WHEEL STEERING

---------------------------
Moving around:
   u    i    o
   j    k    l
   m    ,    .

anything else : stop

q/z : increase/decrease max speeds by 0.05, steering angle by 0.03
w/x : increase/decrease linear speed by 0.05, steering angle by 0.03
e/c : increase/decrease angular speed by 0.05, steering angle by 0.03

CTRL-C to quit
"""


class PublishThread(threading.Thread):
    def __init__(self, rate: float):
        super(PublishThread, self).__init__()
        self.publisher = rospy.Publisher('cmd_vel', Twist, queue_size=1)

        self.outphase_mode: bool = True

        self.linear_x: int = 0
        self.angular_z: int = 0

        self.linear_speed: float = 0.0
        self.angular_speed: float = 0.0
        self.steering_angle: float = 0.0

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
                print(f"Waiting for subscriber to connect to {self.publisher.name}")
            rospy.sleep(0.5)
            i += 1
            i = i % 5
        if rospy.is_shutdown():
            raise Exception("Got shutdown request before subscribers connected")

    def switch_mode(self) -> None:
        self.outphase_mode = not self.outphase_mode

    def update(self, lin_x: int,
               ang_z: int,
               lin_speed: float,
               ang_speed: float,
               steer_angle: float):
        self.condition.acquire()

        self.linear_x = lin_x
        self.angular_z = ang_z
        self.linear_speed = lin_speed
        self.angular_speed = ang_speed
        self.steering_angle = steer_angle

        # Notify publish thread that we have a new message.
        self.condition.notify()
        self.condition.release()

    def stop(self):
        self.done = True
        self.update(0, 0, 0, 0, 0)
        self.join()

    def run(self):
        twist = Twist()
        while not self.done:
            self.condition.acquire()
            # Wait for a new message or timeout.
            self.condition.wait(self.timeout)

            twist.linear.x = self.linear_x * self.linear_speed
            twist.linear.y = 0
            twist.linear.z = 0
            twist.angular.x = 0
            twist.angular.y = 0
            if self.outphase_mode:
                twist.angular.z = self.angular_z * self.angular_speed
            else:
                twist.angular.z = self.angular_z * self.steering_angle

            self.condition.release()

            self.publisher.publish(twist)

        # Publish stop message when thread exits.
        self.publisher.publish(Twist())


class PublishLockStatus(threading.Thread):
    def __init__(self):
        super(PublishLockStatus, self).__init__()
        rospy.on_shutdown(self.stop)
        self.rate: rospy.Rate = rospy.Rate(10)
        self.done: bool = False
        self.keyboard_lock: rospy.Publisher = rospy.Publisher("key_lock", Bool, queue_size=1)
        self.start()

    def run(self):
        try:
            while not self.done:
                self.keyboard_lock.publish(Bool(True))
                self.rate.sleep()
        except rospy.ROSInterruptException:
            pass

    def stop(self):
        self.done = True
        try:
            for ind in range(10):
                self.keyboard_lock.publish(Bool(False))
                self.rate.sleep()
        except rospy.ROSInterruptException:

            pass
        self.join()


class PublishOutphase(threading.Thread):
    def __init__(self, pub_thread: threading.Thread):
        super(PublishOutphase, self).__init__()
        rospy.on_shutdown(self.stop)
        self.rate: rospy.Rate = rospy.Rate(10)
        self.done: bool = False
        self.p_thread: threading.Thread = pub_thread
        self.outphase_pub: rospy.Publisher = rospy.Publisher("outphase_steering", Bool, queue_size=1)
        self.start()

    def run(self):
        try:
            while not self.done:
                self.outphase_pub.publish(Bool(self.p_thread.outphase_mode))
                self.rate.sleep()
        except rospy.ROSInterruptException:
            pass

    def stop(self):
        self.done = True
        try:
            for _ in range(10):
                self.outphase_pub.publish(Bool(False))
                self.rate.sleep()
        except rospy.ROSInterruptException:
            pass
        self.join()


class NexusTeleop():
    def __init__(self):
        self.ph: PiksiHandler = PiksiHandler(ip="85.85.85.60")

        self.moveBindings = {  # (lin_x, ang_z)
            'i': (1, 0),
            'o': (1, -1),
            'u': (1, 1),
            'j': (0, 1),
            'l': (0, -1),
            ',': (-1, 0),
            '.': (-1, 1),
            'm': (-1, -1),
        }

        self.speedBindings = {  # (lin_speed, ang_speed, steer_angle)
            'q': (0.05, 0.05, 0.03),
            'z': (-0.05, -0.05, -0.03),
            'w': (0.05, 0, 0),
            'x': (-0.05, 0, 0),
            'e': (0, 0.05, 0.03),
            'c': (0, -0.05, -0.03),
        }

        # [min, max]
        self.speed_limits = [0.04, 1.51]
        self.turn_limits = [0.04, 1.01]
        self.steering_limits = [0.09, 1.01]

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

        linear_speed = rospy.get_param("~linear_speed", 0.05)
        angular_speed = rospy.get_param("~angular_speed", 0.05)
        steering_angle = rospy.get_param("~steering_angle", 0.1)
        repeat = rospy.get_param("~repeat_rate", 0.0)
        key_timeout = rospy.get_param("~key_timeout", 0.0)
        if key_timeout == 0.0:
            key_timeout = None

        pub_thread = PublishThread(repeat)
        pub_outphase_thread = PublishOutphase(pub_thread)
        pub_status_thread = PublishLockStatus()
        estop_service = rospy.ServiceProxy("/nexus/e_stop", SetBool)

        linear_x = 0
        angular_z = 0
        status = 0

        try:
            pub_thread.wait_for_subscribers()
            pub_thread.update(linear_x, angular_z, linear_speed, angular_speed, steering_angle)

            self.print_msg(pub_thread.outphase_mode)
            print(self.vels(linear_speed, angular_speed, steering_angle))
            while True:
                key = self.getKey(key_timeout)
                if key in self.moveBindings.keys():
                    linear_x = self.moveBindings[key][0]
                    angular_z = self.moveBindings[key][1]
                    if key in ['j', 'l'] and angular_speed > 0.05:
                        if self.robot_is_inside():
                            angular_speed = 0.05
                            print(f"The robot is currently inside, resetting the angular speed to {angular_speed}")
                            print(self.vels(linear_speed, angular_speed, steering_angle))
                elif key == 'r':
                    linear_speed = rospy.get_param("~linear_speed", 0.05)
                    angular_speed = rospy.get_param("~angular_speed", 0.05)
                    steering_angle = rospy.get_param("~steering_angle", 0.1)
                    print(self.vels(linear_speed, angular_speed, steering_angle))
                elif key in self.speedBindings.keys():
                    linear_x = 0
                    angular_z = 0
                    if self.speed_limits[0] <= linear_speed + self.speedBindings[key][0] <= self.speed_limits[1]:
                        linear_speed = linear_speed + self.speedBindings[key][0]
                    if self.turn_limits[0] <= angular_speed + self.speedBindings[key][1] <= self.turn_limits[1]:
                        angular_speed = angular_speed + self.speedBindings[key][1]
                    if self.steering_limits[0] <= steering_angle + self.speedBindings[key][2] <= self.steering_limits[1]:
                        steering_angle = steering_angle + self.speedBindings[key][2]
                    print(self.vels(linear_speed, angular_speed, steering_angle))
                    if (status == 14):
                        self.print_msg(pub_thread.outphase_mode)
                    status = (status + 1) % 15
                elif key == 's':
                    pub_thread.switch_mode()
                    self.print_msg(pub_thread.outphase_mode)
                    print(self.vels(linear_speed, angular_speed, steering_angle))
                elif key == ' ':
                    emsg = SetBoolRequest()
                    emsg.data = True
                    estop_service.call(emsg)
                    r = rospy.Rate(0.5)  # sleep 2 second
                    r.sleep()
                    emsg.data = False
                    estop_service.call(emsg)
                else:
                    # Skip updating cmd_vel if key timeout and robot already
                    # stopped.
                    if key == '' and linear_x == 0 and angular_z == 0:
                        continue
                    linear_x = 0
                    angular_z = 0
                    if (key == '\x03'):
                        break

                pub_thread.update(linear_x, angular_z, linear_speed, angular_speed, steering_angle)
        except Exception as e:
            print(e)

        finally:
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

    def vels(self, lin, ang, steer):
        return f"currently:\tspeed {lin:.4f}\tturn {ang:.4f}\tsteering angle {steer:.2f}"

    def print_msg(self, outphase: bool) -> str:
        os.system('clear')
        if outphase:
            print(msg_outphase)
        else:
            print(msg_inphase)


def main():
    rospy.init_node('teleop_twist_keyboard')
    NexusTeleop()


if __name__ == "__main__":
    main()
