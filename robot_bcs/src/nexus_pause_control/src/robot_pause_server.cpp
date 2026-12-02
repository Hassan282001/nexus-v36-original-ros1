#include "../include/robot_pause_server.hpp"
#include <geometry_msgs/Twist.h>
#include <math.h>

RobotPauseServer::RobotPauseServer(ros::NodeHandle nh, ros::NodeHandle pnh) : _nh(nh), _pnh(nh)
{
    _nh.getParam("threshold", _threshold);
    this->_subscriber = _nh.subscribe("odom_topic", 1, &RobotPauseServer::odom_cb, this);
    this->_publisher = _nh.advertise<geometry_msgs::Twist>("velocity_topic", 1);
    this->_as = std::make_shared<actionlib::SimpleActionServer<nexus_pause_control::PauseAction>>(nh, "pause_robot_action", boost::bind(&RobotPauseServer::action_cb, this, _1), false);
    this->_as->start();
}

RobotPauseServer::~RobotPauseServer()
{
    this->_control_thread_boolean = false;
    if (this->_control_thread.joinable())
    {
        this->_control_thread.join();
    }
}

void RobotPauseServer::initializeThread()
{
    ROS_INFO("PAUSE_SERVER : thread init");
    this->_control_thread_boolean = true;
    this->_control_thread = std::thread(&RobotPauseServer::control, this);
}

void RobotPauseServer::odom_cb(const nav_msgs::Odometry &msg)
{
    this->_odom_recieved = true;
    this->_odom = msg.twist.twist.linear;
}

void RobotPauseServer::action_cb(
    const nexus_pause_control::PauseGoalConstPtr &goal)
{

    if (goal->pause)
    {

        if (!(this->_odom_recieved))
        {
            ROS_WARN("[PauseServer]: Have not received odom, pausing anyway");
        }
        else
        {
            // TODO this should just be fabs(_odom.x), since squaring is more expensive operation
            double speed = _odom.x * _odom.x;

            while (speed > _threshold)
            {
                this->_publisher.publish(geometry_msgs::Twist());
                speed = _odom.x * _odom.x;
            }
        }

        _hold_pause = true;
        _as->setSucceeded(nexus_pause_control::PauseResult());
        return;
    }
    else
    {
        _hold_pause = false;
        _as->setSucceeded(nexus_pause_control::PauseResult());
        return;
    }

    return;
}

void RobotPauseServer::control()
{
    ros::Rate rate(15);
    while (_control_thread_boolean)
    {
        if (_hold_pause)
        {
            _publisher.publish(geometry_msgs::Twist());
        }

        rate.sleep();
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_pause_server");
    ros::NodeHandle nh, pnh("~");
    RobotPauseServer pause_server(nh, pnh);
    pause_server.initializeThread();

    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();
    return 0;
}