#!/usr/bin/env python3
"""Field-computer side of the PS4 bridge (ROS 1 Noetic, runs INSIDE the bcs container, from /tmp).

Reads lines "<linear m/s> <angular rad/s>" from stdin (sent by ps4_to_fieldpc.py on the laptop over SSH)
and publishes exactly what the original keyboard teleop (nexus_teleop/teleop_twist_keyboard.py) publishes:
  /nexus/key_vel            geometry_msgs/Twist  20 Hz (twist_mux input "keyboard", priority 100, timeout 0.5 s)
  /nexus/key_lock           std_msgs/Bool True   10 Hz (False x10 at the end, like the original)
  /nexus/outphase_steering  std_msgs/Bool True   10 Hz (out-of-phase mode: angular.z = yaw rate)
Safety: zero if no fresh line for 0.3 s; hard caps 0.15 m/s and 0.15 rad/s; on end of input (laptop
script quit, SSH or Wi-Fi lost) zeros for 1 s, key_lock False, exit. Behind it, twist_mux drops key_vel after
0.5 s and the base controller zeroes after 1 s without commands (base_controller_real.cpp:389).
Written 2026-12-01 for the first run of the original system on robot V3-6.
"""
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

VMAX, WMAX, STALE = 0.15, 0.15, 0.3
latest = {"v": 0.0, "w": 0.0, "t": 0.0, "eof": False}
lock = threading.Lock()


def reader():
    for line in sys.stdin:
        try:
            v, w = (float(x) for x in line.split()[:2])
        except ValueError:
            continue
        v = max(-VMAX, min(VMAX, v))
        w = max(-WMAX, min(WMAX, w))
        with lock:
            latest.update(v=v, w=w, t=time.monotonic())
    with lock:
        latest["eof"] = True


def main():
    rospy.init_node("ps4_bridge", anonymous=False, disable_signals=True)
    pub_vel = rospy.Publisher("/nexus/key_vel", Twist, queue_size=1)
    pub_lock = rospy.Publisher("/nexus/key_lock", Bool, queue_size=1)
    pub_out = rospy.Publisher("/nexus/outphase_steering", Bool, queue_size=1)
    threading.Thread(target=reader, daemon=True).start()
    rate = rospy.Rate(20)
    n = 0
    last = None
    sys.stderr.write("[field] ps4_bridge running (caps %.2f m/s, %.2f rad/s)\n" % (VMAX, WMAX))
    try:
        while not rospy.is_shutdown():
            with lock:
                v, w, t, eof = latest["v"], latest["w"], latest["t"], latest["eof"]
            if eof:
                sys.stderr.write("[field] input ended: stopping\n")
                break
            if time.monotonic() - t > STALE:
                v = w = 0.0
            msg = Twist()
            msg.linear.x, msg.angular.z = v, w
            pub_vel.publish(msg)
            if n % 2 == 0:
                pub_lock.publish(Bool(True))
                pub_out.publish(Bool(True))
            cur = (round(v, 3), round(w, 3))
            if cur != last:
                sys.stderr.write("[field] %s key_vel v=%+.3f w=%+.3f\n" % (time.strftime("%H:%M:%S"), v, w))
                last = cur
            n += 1
            rate.sleep()
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(20):
            pub_vel.publish(Twist())
            time.sleep(0.05)
        for _ in range(10):
            pub_lock.publish(Bool(False))
            time.sleep(0.1)
        sys.stderr.write("[field] ps4_bridge ended\n")


if __name__ == "__main__":
    main()
