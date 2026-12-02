#!/usr/bin/env python
import rospy
from nav_msgs.msg import Odometry

class PrintData:
    def __init__(self):
        self.gps = []
        self.odom = []
        self.vo = []
    
    def updateGPS(self, t):
        self.gps.append(t)
        while (len(self.gps) > 1):
            self.gps.pop(0)

        self.printData()

    def updateOdom(self, t):
        self.odom.append(t)
        while (len(self.odom) > 1):
            self.odom.pop(0)

        self.printData()

    def updateVO(self, t):
        self.vo.append(t)
        while (len(self.vo) > 1):
            self.vo.pop(0)

        self.printData()

    def printData(self):
        if len(self.gps) and len(self.odom) and len(self.vo):
            av = (self.gps[0] + self.odom[0] + self.vo[0])/3
            av = (self.odom[0] + self.vo[0])/2
            print ("gps ", self.gps[0], abs(self.gps[0] - av))
            print ("odom ", self.odom[0], abs(self.odom[0] - av))
            print ("vo ", self.vo[0], abs(self.vo[0] - av))
            print ('\n')
    
class CompareTime:
    def __init__(self):
        self.pd = PrintData()
        self.gps_sub = rospy.Subscriber("/nexus/gps_position", Odometry, self.gps_cb)
        self.odom_sub = rospy.Subscriber("/nexus/four_wheel/odom", Odometry, self.odom_cb)
        self.vo_sub = rospy.Subscriber("/nexus/rtabmap/odom", Odometry, self.vo_cb)

    def gps_cb(self, msg):
        self.pd.updateGPS(msg.header.stamp.to_sec())

    def odom_cb(self, msg):
        self.pd.updateOdom(msg.header.stamp.to_sec())

    def vo_cb(self, msg):
        self.pd.updateVO(msg.header.stamp.to_sec())

def main():
    rospy.init_node("compare_time")
    ct = CompareTime()
    rospy.spin()

if __name__ == "__main__":
    main()