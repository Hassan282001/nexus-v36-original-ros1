#pragma once

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>

#include "ros/ros.h"
#include "sensor_msgs/LaserScan.h"

#include <actionlib/client/simple_action_client.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>

#include <nexus_pause_control/PauseGoal.h>
#include <nexus_pause_control/PauseAction.h>

//                       +------------+
//        +--------------+            +------------+
//        v              | TRIGGERING |            v
// +-------------+       |            |      +------------+
// |             +-----> +------------+----> |            |
// | UNTRIGGERED |                           | TRIGGERED  |
// |             +----> +--------------+---> |            |
// +-------------+      |              |     +------------+
//        ^             | UNTRIGGERING |           ^
//        +-------------+              +-----------+
//                      +--------------+
//
// UnTriggered: Nothing is within the trigger range of the lidar
// Triggering: Something is within the triggering range of the lidar
//             We wait for a delay, if the object is within range for long enough, we go to triggered state
// Triggered: Something is within the trigger range of the lidar for long enough, we pause the robot
// UnTriggering: The object is no longer in the triggering range of the lidar, we wait for a delay
//               if the object is out of range for long enough, we unpause the robot
//

enum class PauserState
{
    UNTRIGGERED,
    TRIGGERING,
    TRIGGERED,
    UNTRIGGERING,
};

using Seconds = std::chrono::duration<double>;

class LidarPauser
{

public:
    LidarPauser(ros::NodeHandle &nodeHandle,
                bool &isFrontLidar,
                std::string &lidarTopic,
                double &distanceThreshold,
                double &triggerTimeout,
                double &untriggerTimeout,
                bool &activateOnStart);

    void lidarCallback(const sensor_msgs::LaserScan::ConstPtr &lidarData);

private:
    std::string lidarName = "";

    // Duration is in seconds
    double triggerTimeout;
    double untriggerTimeout;
    std::chrono::time_point<std::chrono::high_resolution_clock> timeoutStartTime;

    unsigned int closestPointPrintCount = 0;
    unsigned int noPointPrintCount = 0;
    double distanceThreshold = 0;
    int countThreshold = 0;

    bool isActive;
    PauserState pauserState;
    ddynamic_reconfigure::DDynamicReconfigure dynamicReconfigure;

    ros::Subscriber lidarDataSubscriber;
    const std::string ActionName = "/nexus/pause_robot_interface_lidar";
    std::shared_ptr<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>> pauseRobotClient;

    void onPause();
    void onUnPause();

    void setIsActive(bool isActive);
    void setTriggerTimeout(double timeout);
    void setUntriggerTimeout(double timeout);
};
