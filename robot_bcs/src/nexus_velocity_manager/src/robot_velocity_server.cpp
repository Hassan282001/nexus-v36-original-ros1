#include "../include/robot_velocity_server.hpp"
#include <geometry_msgs/Twist.h>

#include <math.h>

RobotVelocityServer::RobotVelocityServer(ros::NodeHandle nh, ros::NodeHandle pnh) : _nh(nh), _pnh(pnh), _rate(10)
{
    _pnh.getParam("threshold", _threshold);
    _pnh.getParam("slow_speed", _slow_speed);
    _pnh.getParam("fast_speed", _fast_speed);

    if (_fast_speed < 0)
    {
        ROS_ERROR("RobotVelocityServerFast speed cannot be less than zero, switching signs");
        _fast_speed *= -1;
    }

    if (_slow_speed < 0)
    {
        ROS_ERROR("[RobotVelocityServer]: Slow speed cannot be less than zero, switching signs");
        _slow_speed *= -1;
    }

    if (_fast_speed < _slow_speed)
    {
        ROS_ERROR("[RobotVelocityServer]: Fast speed cannot be smaller than slow speed, swapping them");
        std::swap(_fast_speed, _slow_speed);
    }

    ros::NodeHandle dd_nh("~/velocity_manager");
    ddr = std::make_shared<ddynamic_reconfigure::DDynamicReconfigure>(dd_nh);
    setupReconfigure();

    this->_subscriber = _nh.subscribe("odom_topic", 1, &RobotVelocityServer::odom_cb, this);
    this->_publisher = _nh.advertise<geometry_msgs::Twist>("velocity_topic", 1);
    this->_as = std::make_shared<actionlib::SimpleActionServer<nexus_velocity_manager::VelocityAction>>(nh, "velocity_robot_action", boost::bind(&RobotVelocityServer::action_cb, this, _1), false);
    this->_as->start();
}

void RobotVelocityServer::setupReconfigure()
{
    ddr->registerVariable<double>("slow_speed",
                                  _slow_speed,
                                  boost::bind(&RobotVelocityServer::slowSpeedCb,
                                              this,
                                              _1),
                                  "slow_speed",
                                  0.05,
                                  1.0);

    ddr->registerVariable<double>("fast_speed",
                                  _fast_speed,
                                  boost::bind(&RobotVelocityServer::fastSpeedCb,
                                              this,
                                              _1),
                                  "fast_speed",
                                  0.1,
                                  1.0);

    ddr->registerVariable<bool>("enable_modulation",
                                _enable_modulation,
                                boost::bind(&RobotVelocityServer::enableModulationCb,
                                            this,
                                            _1),
                                "enable_modulation");
    ddr->publishServicesTopics();
}

void RobotVelocityServer::enableModulationCb(bool v)
{
    _enable_modulation = v;
}

void RobotVelocityServer::slowSpeedCb(double v)
{
    if (v > _fast_speed)
    {
        ROS_WARN("[RobotVelocityServer]: Requested slow speed is greater than current fast speed.");
    }
    _slow_speed = v;
}

void RobotVelocityServer::fastSpeedCb(double v)
{
    if (v < _slow_speed)
    {
        ROS_WARN("[RobotVelocityServer]: Requested fast speed is less than current slow speed.");
    }
    _fast_speed = v;
}

RobotVelocityServer::~RobotVelocityServer()
{
    this->_control_thread_boolean = false;
    if (this->_control_thread.joinable())
    {
        this->_control_thread.join();
    }
}

void RobotVelocityServer::control()
{
    ros::Rate rate(15);

    while (_control_thread_boolean)
    {
        if (_speed_command_lock.try_lock())
        {

            if (_fast_speed < _slow_speed)
            {
                ROS_WARN_THROTTLE(5, "[RobotVelocityServer]: Fast speed is less than slow speed. Slow speed will be use as fast speed");
            }
            geometry_msgs::Twist msg;
            msg.linear.x = _enable_modulation && !_hold_slow ? std::max(_slow_speed, _fast_speed) : std::min(_slow_speed, _fast_speed);

            _publisher.publish(msg);
            _speed_command_lock.unlock();
        }

        rate.sleep();
    }
}

void RobotVelocityServer::initializeThread()
{
    ROS_INFO("[RobotVelocityServer]: thread init");
    this->_control_thread_boolean = true;
    this->_control_thread = std::thread(&RobotVelocityServer::control, this);
}

void RobotVelocityServer::odom_cb(const nav_msgs::Odometry &msg)
{
    this->_odom_recieved = true;
    this->_odom = msg.twist.twist.linear;
}

void RobotVelocityServer::action_cb(
    const nexus_velocity_manager::VelocityGoalConstPtr &goal)
{
    if (!this->_odom_recieved)
    {
        ROS_ERROR("[RobotVelocityServer]: Have not received odom");
        _as->setAborted(nexus_velocity_manager::VelocityResult());
        return;
    }

    if (goal->deccelerate)
    {

        double speed = fabs(_odom.x);

        {
            std::lock_guard<std::mutex> lock(_speed_command_lock);
            geometry_msgs::Twist msg;
            msg.linear.x = std::min(_slow_speed, _fast_speed);

            while (fabs(speed - std::min(_slow_speed, _fast_speed)) > _threshold)
            {
                this->_publisher.publish(msg);
                speed = fabs(_odom.x);
                _rate.sleep();
            }
        }

        _hold_slow = true;
        _as->setSucceeded(nexus_velocity_manager::VelocityResult());
        return;
    }
    else
    {
        _hold_slow = false;
        _as->setSucceeded(nexus_velocity_manager::VelocityResult());
        return;
    }

    return;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_velocity_server");
    ros::NodeHandle nh, pnh("~");
    RobotVelocityServer velocity_server(nh, pnh);
    velocity_server.initializeThread();

    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();
    return 0;
}
