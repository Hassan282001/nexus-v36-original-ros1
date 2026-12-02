#pragma once

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>

#include "ros/ros.h"
#include "std_msgs/Bool.h" 
#include "sensor_msgs/LaserScan.h"

#include <actionlib/client/simple_action_client.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>

#include <nexus_pause_control/PauseGoal.h>
#include <nexus_pause_control/PauseAction.h>

#include <nexus_action_service_definition/readPLCRegister.h>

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

class PLCLidarPauser
{

public:
    PLCLidarPauser(ros::NodeHandle &nodeHandle,
                   bool &isFrontLidar,
                   std::string &lidarTopic,
                   double &triggerTimeout,
                   double &untriggerTimeout,
                   bool &activateOnStart);

private:
    // Duration is in seconds, stored in a double
    double triggerTimeout;
    double untriggerTimeout;
    std::chrono::time_point<std::chrono::high_resolution_clock> timeoutStartTime;
   
    std::string lidarName = "";
    int triggerCount = 0;
    double distanceThreshold = 0;
    int countThreshold = 0;

    bool isActive;
    PauserState pauserState;
    ddynamic_reconfigure::DDynamicReconfigure dynamicReconfigure;

    const std::string ActionName = "/nexus/pause_robot_interface_lidar";
    std::shared_ptr<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>> pauseRobotClient;
    ros::Subscriber lidarTopicSubscriber;

    void lidarCallback(const std_msgs::Bool::ConstPtr& msg);
    void onPause();
    void onUnPause();

    std::string getLidarName();

    void setIsActive(bool isActive);
    void setTriggerTimeout(double timeout);
    void setUntriggerTimeout(double timeout);
};
