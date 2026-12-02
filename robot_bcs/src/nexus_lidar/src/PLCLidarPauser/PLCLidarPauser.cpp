
#include "PLCLidarPauser.hpp"

PLCLidarPauser::PLCLidarPauser(ros::NodeHandle &nodeHandle,
                               bool &isFrontLidar,
                               std::string &lidarTopic,
                               double &triggerTimeout,
                               double &untriggerTimeout,
                               bool &activateOnStart)
    : triggerTimeout(triggerTimeout), untriggerTimeout(untriggerTimeout), dynamicReconfigure(nodeHandle), isActive(activateOnStart)

{
    this->lidarTopicSubscriber = nodeHandle.subscribe(lidarTopic, 1, &PLCLidarPauser::lidarCallback, this);

    this->dynamicReconfigure.registerVariable<bool>("is_active", this->isActive, boost::bind(&PLCLidarPauser::setIsActive, this, _1), "Enables or disables the lidar");
    this->dynamicReconfigure.registerVariable<double>("trigger_timeout", this->triggerTimeout, boost::bind(&PLCLidarPauser::setTriggerTimeout, this, _1), "Time in seconds to wait before considering an object to be in the trigger range", 0.1, 100.0);
    this->dynamicReconfigure.registerVariable<double>("untrigger_timeout", this->untriggerTimeout, boost::bind(&PLCLidarPauser::setUntriggerTimeout, this, _1), "Time in seconds to wait before considering an object to be out of the trigger range", 0.1, 100.0);
    this->dynamicReconfigure.publishServicesTopics();

    std::string actionName = PLCLidarPauser::ActionName + (isFrontLidar ? "_front" : "_back");
    pauseRobotClient = std::make_shared<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>>(actionName, true);
    pauseRobotClient->waitForServer(ros::Duration(2));
    if (!this->pauseRobotClient->isServerConnected())
    {
        ROS_WARN("Failed to connect to the pause server");
    }

    pauserState = PauserState::UNTRIGGERED;
    onUnPause();
   
    this->lidarName = std::string(isFrontLidar ? "Front" : "Rear") + " Lidar";
}

void PLCLidarPauser::lidarCallback(const std_msgs::Bool::ConstPtr& msg)
{
    if (!this->isActive)
    {
        return;
    }

    auto currentTime = std::chrono::high_resolution_clock::now();
    auto timeDelta = Seconds(currentTime - this->timeoutStartTime);

    bool isWithinTriggerRange = msg->data;
    if (isWithinTriggerRange && this->pauserState == PauserState::UNTRIGGERED)
    {
        this->pauserState = PauserState::TRIGGERING;
        this->timeoutStartTime = std::chrono::high_resolution_clock::now();
        ROS_INFO("[%s]: PauserState: TRIGGERING", this->lidarName.c_str());
        return;
    }

    if (!isWithinTriggerRange && this->pauserState == PauserState::TRIGGERING)
    {
        this->pauserState = PauserState::UNTRIGGERED;
        ROS_INFO("[%s]: PauserState: UNTRIGGERED, TriggerTimeout = %fs, Timeout = %fs", this->lidarName.c_str(), this->triggerTimeout, timeDelta);
        return;
    }

    bool isTriggerTimeoutElapsed = timeDelta > Seconds(this->triggerTimeout);
    if (isWithinTriggerRange && isTriggerTimeoutElapsed && this->pauserState != PauserState::TRIGGERED)
    {
        this->pauserState = PauserState::TRIGGERED;
        ROS_INFO("[%s]: PauserState: TRIGGERED", this->lidarName.c_str());
        onPause();
        return;
    }

    if (!isWithinTriggerRange && this->pauserState == PauserState::TRIGGERED)
    {
        this->pauserState = PauserState::UNTRIGGERING;
        this->timeoutStartTime = std::chrono::high_resolution_clock::now();
        ROS_INFO("[%s]: PauserState: UNTRIGGERING", this->lidarName.c_str());
        return;
    }

    if (isWithinTriggerRange && this->pauserState == PauserState::UNTRIGGERING)
    {
        this->pauserState = PauserState::TRIGGERED;
        ROS_INFO("[%s]: PauserState: TRIGGERED, UnTriggerTimeout = %fs, Timeout = %fs", this->lidarName.c_str(), this->untriggerTimeout, timeDelta);
        return;
    }

    bool isUntriggerTimeoutElapsed = timeDelta > Seconds(this->untriggerTimeout);
    if (!isWithinTriggerRange && isUntriggerTimeoutElapsed && this->pauserState != PauserState::UNTRIGGERED)
    {
        this->pauserState = PauserState::UNTRIGGERED;
        ROS_INFO("[%s]: PauserState: UNTRIGGERED", this->lidarName.c_str());
        onUnPause();
        return;
    }
}

void PLCLidarPauser::onPause()
{
    ROS_INFO("[%s]: Detected object within trigger range", this->lidarName.c_str());

    if (!this->pauseRobotClient->isServerConnected())
    {
        ROS_WARN("[%s]: Failed to connect to the pause server", this->lidarName.c_str());
        return;
    }

    nexus_pause_control::PauseGoal goal;
    goal.pause = true;
    this->pauseRobotClient->sendGoalAndWait(goal);
}

void PLCLidarPauser::onUnPause()
{
    ROS_INFO("[%s]: No longer detecting object within trigger range", this->lidarName.c_str());

    if (!this->pauseRobotClient->isServerConnected())
    {
        ROS_WARN("[%s]: Failed to connect to the pause server", this->lidarName.c_str());
        return;
    }

    nexus_pause_control::PauseGoal goal;
    goal.pause = false;
    this->pauseRobotClient->sendGoalAndWait(goal);
}

void PLCLidarPauser::setIsActive(bool isActive)
{
    this->isActive = isActive;

    if (!this->isActive)
    {
        ROS_INFO("[%s]: Deactivated by dynamic reconfigure, forcing an unpause", this->lidarName.c_str());
        this->pauserState = PauserState::UNTRIGGERED;
        onUnPause();
        return;
    }

    ROS_INFO("[%s]: Lidar Pauser is ACTIVE", this->lidarName.c_str());
}

void PLCLidarPauser::setTriggerTimeout(double timeout)
{
    this->triggerTimeout = std::clamp(timeout, 0.1, 100.0);
}

void PLCLidarPauser::setUntriggerTimeout(double timeout)
{
    this->untriggerTimeout = std::clamp(timeout, 0.1, 100.0);
}
