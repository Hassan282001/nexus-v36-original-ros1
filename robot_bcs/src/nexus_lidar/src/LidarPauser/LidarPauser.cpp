
#include "LidarPauser.hpp"

LidarPauser::LidarPauser(ros::NodeHandle &nodeHandle,
                         bool &isFrontLidar,
                         std::string &lidarTopic,
                         double &distanceThreshold,
                         double &triggerTimeout,
                         double &untriggerTimeout,
                         bool &activateOnStart)
    : distanceThreshold(distanceThreshold), triggerTimeout(triggerTimeout), untriggerTimeout(untriggerTimeout), dynamicReconfigure(nodeHandle), isActive(activateOnStart)

{
    this->lidarDataSubscriber = nodeHandle.subscribe(lidarTopic, 1, &LidarPauser::lidarCallback, this);

    this->dynamicReconfigure.registerVariable<bool>("is_active", this->isActive, boost::bind(&LidarPauser::setIsActive, this, _1), "Enables or disables the lidar");
    this->dynamicReconfigure.registerVariable<double>("trigger_timeout", this->triggerTimeout, boost::bind(&LidarPauser::setTriggerTimeout, this, _1), "Time in seconds to wait before considering an object to be in the trigger range", 0.1, 100.0);
    this->dynamicReconfigure.registerVariable<double>("untrigger_timeout", this->untriggerTimeout, boost::bind(&LidarPauser::setUntriggerTimeout, this, _1), "Time in seconds to wait before considering an object to be out of the trigger range", 0.1, 100.0);
    this->dynamicReconfigure.publishServicesTopics();

    std::string actionName = LidarPauser::ActionName + (isFrontLidar ? "_front" : "_back");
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

void LidarPauser::lidarCallback(const sensor_msgs::LaserScan::ConstPtr &lidarData)
{
    if (!this->isActive)
    {
        return;
    }

    int rangeMin = lidarData->range_min;
    int rangeMax = lidarData->range_max;

    std::vector<float> ranges = lidarData->ranges;
    std::vector<float> rangesFiltered;
    std::copy_if(ranges.begin(), ranges.end(), std::back_inserter(rangesFiltered), [&](float x)
                 { return x > 0.1 && x <= rangeMax && x >= rangeMin; });

    bool isWithinTriggerRange = false;
    if (rangesFiltered.empty())
    {
        // There are no points in the lidar range
        isWithinTriggerRange = false;

        noPointPrintCount++;
        if (noPointPrintCount % 40 == 0)
        {
            ROS_INFO("[%s]: No points in lidar range", this->lidarName.c_str());
        }
    }
    else
    {
        std::vector<float>::iterator closestPointItr = std::min_element(rangesFiltered.begin(), rangesFiltered.end());
        float closestPoint = *closestPointItr;

        closestPointPrintCount++;
        if (closestPointPrintCount % 40 == 0)
        {
            ROS_INFO("[%s]: Closest Point: %f", this->lidarName.c_str(), closestPoint);
        }

        isWithinTriggerRange = closestPoint <= this->distanceThreshold;
    }

    auto currentTime = std::chrono::high_resolution_clock::now();
    auto timeDelta = Seconds(currentTime - this->timeoutStartTime);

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
        ROS_INFO("[%s]: PauserState: UNTRIGGERED, TriggerTimeout = %fs, Timeout = %fs", this->lidarName.c_str(), this->triggerTimeout, timeDelta.count());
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
        double timeDeltaSeconds = timeDelta.count();
        ROS_INFO("[%s]: PauserState: TRIGGERED, UnTriggerTimeout = %fs, Timeout = %fs", this->lidarName.c_str(), this->untriggerTimeout, timeDeltaSeconds);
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

void LidarPauser::onPause()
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

void LidarPauser::onUnPause()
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

void LidarPauser::setIsActive(bool isActive)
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

void LidarPauser::setTriggerTimeout(double timeout)
{
    this->triggerTimeout = std::clamp(timeout, 0.1, 100.0);
}

void LidarPauser::setUntriggerTimeout(double timeout)
{
    this->untriggerTimeout = std::clamp(timeout, 0.1, 100.0);
}
