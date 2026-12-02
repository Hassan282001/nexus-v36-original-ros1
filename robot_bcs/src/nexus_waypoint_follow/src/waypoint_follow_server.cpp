#include "waypoint_follow_server.hpp"
#include <nexus_waypoint_follow/FeedbackData.h>

WaypointFollowServer::WaypointFollowServer(ros::NodeHandle &nh, ros::NodeHandle &pnh) : _nh(nh), _pnh(pnh), _rate(5)
{
    _vel_pub = nh.advertise<geometry_msgs::Twist>("waypoint_follow_vel", 1);
    _vel_lock_pub = nh.advertise<std_msgs::Bool>("waypoint_follow_vel_lock", 1);
    _feedback_pub = nh.advertise<nexus_waypoint_follow::FeedbackData>("navigation/internal/feedback", 1);

    _pause_service = nh.advertiseService("navigation/pause",
                                         &WaypointFollowServer::pause_cb, this);
    _set_weeding_service = nh.advertiseService(
        "navigation/weeding", &WaypointFollowServer::start_is_over_crop, this);

    _feedback_timer = nh.createTimer(ros::Duration(0.2), std::bind(&WaypointFollowServer::publish_feedback, this));

    ros::NodeHandle pid_nh("~/pid");
    _pid_ddr = std::make_unique<ddynamic_reconfigure::DDynamicReconfigure>(pid_nh);
    ros::NodeHandle nav_nh("~/navigation");
    _nav_ddr = std::make_unique<ddynamic_reconfigure::DDynamicReconfigure>(nav_nh);
    ros::NodeHandle thr_nh("~/threshold");
    _thr_ddr = std::make_unique<ddynamic_reconfigure::DDynamicReconfigure>(thr_nh);

    _blackboard = std::make_unique<NavigationBlackBoard>(nh, _nav_ddr, _thr_ddr);
    _navigation_controller = std::make_unique<NavigationController>(nh, _pid_ddr, _nav_ddr, _thr_ddr);
    _nav_ddr->publishServicesTopics();
    _thr_ddr->publishServicesTopics();
    _pid_ddr->publishServicesTopics();

    set_state_machine();

    _is_over_crop_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "is_over_crop", [](bool &data) -> std_msgs::Bool
                                                                                 {std_msgs::Bool msg; msg.data = data; return msg; });
    _is_in_row_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "is_in_row", [](bool &data) -> std_msgs::Bool
                                                                              {std_msgs::Bool msg; msg.data = data; return msg; });
    _pause_action_client = std::make_unique<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>>("pause_robot_interface_autonav");
    if (!_pause_action_client->waitForServer())
    {
        ROS_ERROR("[WayPointFollowClient]: Cannot find pause server");
    }
    _action_server = std::make_unique<actionlib::SimpleActionServer<nexus_waypoint_follow::navigation_taskAction>>(_nh, "navigation/action", boost::bind(&WaypointFollowServer::action_cb, this, _1), false);
    _action_server->start();
}

WaypointFollowServer::~WaypointFollowServer() {}

bool WaypointFollowServer::pause_cb(
    nexus_waypoint_follow::pause::Request &req,
    nexus_waypoint_follow::pause::Response &rep)
{
    _pause = req.pause;
    if (_pause)
        return true;

    zone_check();
    _lock_logging = false;
    _navigation_controller->init_segment();
    if (!_navigation_controller->is_task_complete())
    {
        _state = _navigation_controller->should_align(_blackboard->orientation_tolerance) ? ALIGNMENT : NAVIGATING;
    }
    return true;
}

bool WaypointFollowServer::set_map(int extension_distance,
                                   const std::vector<nav_msgs::Path> &map)
{
    if (map.empty())
    {
        ROS_ERROR("EMPTY MAP");
        return false;
    }
    _navigation_controller->set_map(extension_distance, map);
    return true;
}

void WaypointFollowServer::set_state_machine()
{
    _state_vector.clear();
    _state_vector.push_back(
        std::make_unique<StateNode>(
            IDLE,
            [&]() -> NAVIGATION_STATE
            {
                return NAVIGATION_STATE::IDLE;
            }));

    _state_vector.push_back(
        std::make_unique<StateNode>(
            ALIGNMENT,
            [&]() -> NAVIGATION_STATE
            {
                double angle = _navigation_controller->get_error(CENTER, ANGLE);
                bool complete = std::abs(angle) < 0.5;
                _blackboard->angular_velocity = _navigation_controller->get_pid_correction(CENTER, ANGULAR, ANGLE);
                _blackboard->linear_velocity = 0.0;

                return complete ? ALIGNMENT_CTE : ALIGNMENT;
            }));

    _state_vector.push_back(
        std::make_unique<StateNode>(
            ALIGNMENT_CTE,
            [&]() -> NAVIGATION_STATE
            {
                ROBOT_POSITION position = _blackboard->reverse ? BACK : FRONT;
                double cte = _navigation_controller->get_error(position, CROSS_TRACK_ERROR);
                bool complete = std::abs(cte) < _blackboard->angular_goal_threshold;
                _blackboard->angular_velocity = complete ? 0.0 : -_navigation_controller->get_pid_correction(position, ANGULAR, CROSS_TRACK_ERROR);
                _blackboard->linear_velocity = 0.0;
                return complete ? NAVIGATING : ALIGNMENT_CTE;
            }));

    _state_vector.push_back(
        std::make_unique<StateNode>(
            NAVIGATING,
            [&]() -> NAVIGATION_STATE
            {
                bool is_safe_to_navigate = _navigation_controller->is_safe_to_navigate();
                if (_navigation_controller->is_over_crop() && !is_safe_to_navigate)
                {
                    _blackboard->execution_status = NODE_EXECUTION_STATUS::ERROR_OUTSIDE_SAFETY_ZONE;
                    _pause = true;
                    return NAVIGATING;
                }
                double angle = _navigation_controller->get_error(CENTER, ANGLE);
                if (_navigation_controller->is_over_crop() && std::abs(angle) > _blackboard->orientation_tolerance)
                {
                    _blackboard->execution_status = ERROR_ORIENTATION;
                    _pause = true;
                    return NAVIGATING;
                }

                double cte = _navigation_controller->get_error(_blackboard->reverse ? BACK : FRONT, CROSS_TRACK_ERROR);
                if (_blackboard->enable_path_tolerance && std::abs(cte) > _blackboard->path_tolerance)
                {
                    _blackboard->execution_status = ERROR_PATH_TOLERANCE;
                    _pause = true;
                    return NAVIGATING;
                }

                bool completed = _blackboard->reverse ? _navigation_controller->is_segment_complete_reverse() : _navigation_controller->is_segment_complete();
                if (!completed)
                {
                    _blackboard->angular_velocity = -_navigation_controller->get_pid_correction(_blackboard->reverse ? BACK : FRONT, LINEAR, CROSS_TRACK_ERROR);
                    _blackboard->linear_velocity = _navigation_controller->get_linear_speed(_blackboard->reverse);
                    _blackboard->linear_velocity *= _blackboard->reverse ? -1 : 1;
                    _blackboard->angular_velocity *= _blackboard->reverse ? -1 : 1;
                    return NAVIGATING;
                }

                if (_navigation_controller->is_task_complete())
                {
                    _blackboard->complete = true;
                    return IDLE;
                }
                return _navigation_controller->should_align(_blackboard->orientation_tolerance) ? ALIGNMENT : NAVIGATING;
            }));
}

void WaypointFollowServer::send_correction()
{
    geometry_msgs::Twist command;
    std_msgs::Bool msg_bool;
    msg_bool.data = true;
    if (!_pause)
    {
        command.linear.x = _blackboard->linear_velocity;
        const double angular_limit = _state == NAVIGATING ? 0.3 : 0.2;
        command.angular.z = std::clamp(_blackboard->angular_velocity, -angular_limit, angular_limit);
    }

    _vel_pub.publish(command);
    _vel_lock_pub.publish(msg_bool);
}

void WaypointFollowServer::send_feedback()
{
    nexus_waypoint_follow::navigation_taskFeedback feedback_msg;
    feedback_msg.error_condition = _blackboard->execution_status;
    bool is_over_crop = _navigation_controller->is_over_crop();
    feedback_msg.state = is_over_crop ? OVER_CROP_ROW : _state;
    _action_server->publishFeedback(feedback_msg);
}

void WaypointFollowServer::action_cb(const nexus_waypoint_follow::navigation_taskGoalConstPtr &req)
{
    _navigation_controller->reset_buffer();
    _blackboard->hard_clear();
    _pause = false;
    _lock_logging = false;
    if (!set_map(req->extension_distance, req->paths)) {
        nexus_waypoint_follow::navigation_taskResult result_msg;
        result_msg.result = false;
        _action_server->setSucceeded(result_msg);
        return;
    }

    if (req->stop_after_this_row || req->exit_reverse)
    {
        _navigation_controller->set_navigation_task({});
        _blackboard->reverse = req->exit_reverse;
    }
    else
    {
        _navigation_controller->set_navigation_task(req->id_rows);
        _navigation_controller->reset_offset();
    }
    if (!_navigation_controller->is_task_complete())
    {
        ROS_WARN("[WAYPOINTFOLLOWSERVER] : START CONTROL");
        _state = _navigation_controller->should_align(_blackboard->orientation_tolerance) ? ALIGNMENT : NAVIGATING;
        zone_check();
        control();
    }
    _state = IDLE;
    _pause = false;
    ROS_INFO("[WAYPOINTFOLLOWSERVER] : DONE !");
    nexus_waypoint_follow::navigation_taskResult result_msg;
    result_msg.result = true;
    _action_server->setSucceeded(result_msg);
}

void WaypointFollowServer::zone_check()
{
    if (!_navigation_controller->is_over_crop())
    {
        if (_state == ALIGNMENT || _state == ALIGNMENT_CTE)
        {
            _initial_zone_check_state = _navigation_controller->is_safe_to_rotate();
        }
        else
        {
            _initial_zone_check_state = _navigation_controller->is_safe_to_navigate();
        }
    }
    else
    {
        _initial_zone_check_state = true;
    }
    _pause = !_initial_zone_check_state;
}

void WaypointFollowServer::control()
{
    while (!_blackboard->complete)
    {
        if (_action_server->isPreemptRequested())
        {
            ROS_INFO("PREEMPT !");
            send_correction();
            break;
        }
        if (_blackboard->execution_status == ERROR_MISSING_ODOMETRY && _navigation_controller->is_navigation_ready())
        {
            _state = _navigation_controller->should_align(_blackboard->orientation_tolerance) ? ALIGNMENT : NAVIGATING;
        }
        _blackboard->soft_clear();
        if (_initial_zone_check_state && _navigation_controller->is_navigation_ready())
        {
            _state = _state_vector[_state]->execute();
        }
        else
        {
            if (!_initial_zone_check_state)
            {
                _blackboard->execution_status = ERROR_OUTSIDE_SAFETY_ZONE;
            }
            else
            {
                if (_navigation_controller->is_timestamp_valid(1.0))
                    ROS_ERROR("[WAYPOINT_FOLLOW_SERVER] : control | No map to navigate");
                _blackboard->execution_status = ERROR_MISSING_ODOMETRY;
            }
        }
        print_state();
        send_correction();
        send_feedback();
        _rate.sleep();
    }
}

void WaypointFollowServer::publish_feedback()
{
    nexus_waypoint_follow::FeedbackData fbdata;
    fbdata.in_task = _action_server->isActive();

    fbdata.current_row = _navigation_controller->get_row_information();
    fbdata.pause = _pause;
    fbdata.on_row = _navigation_controller->is_in_row();
    fbdata.weeding = _weeding_state;
    if (fbdata.in_task && _navigation_controller->is_over_crop())
        fbdata.state = _blackboard->execution_status == 0 ? NAVIGATION_STATE_STR[OVER_CROP_ROW] : NODE_EXECUTION_STATUS_STR[_blackboard->execution_status];
    else
        fbdata.state = _blackboard->execution_status == 0 || _state == 0 ? NAVIGATION_STATE_STR[_state] : NODE_EXECUTION_STATUS_STR[_blackboard->execution_status];
    _feedback_pub.publish(fbdata);

    if ((_pause != _pause_action_state) && _pause_action_client->isServerConnected())
    {
        nexus_pause_control::PauseGoal target = nexus_pause_control::PauseGoal();
        target.pause = _pause;
        _pause_action_client->sendGoalAndWait(target);
        _pause_action_state = _pause;
    }
    _is_in_row_pub->publish(_navigation_controller->is_over_crop());
    publish_is_over_crop();
}
void WaypointFollowServer::publish_is_over_crop()
{

    bool weeding = _weeding_state && !_blackboard->reverse &&
                   _navigation_controller->is_over_crop() &&
                   _action_server->isActive();
    _is_over_crop_pub->publish(weeding);
}
bool WaypointFollowServer::start_is_over_crop(
    std_srvs::SetBool::Request &req, std_srvs::SetBool::Response &rep)
{
    _weeding_state = req.data;
    return true;
}

void WaypointFollowServer::print_state()
{
    if (_lock_logging == true)
        return;
    if (_blackboard->execution_status == NO_ERROR)
    {
        double now = ros::Time::now().toSec();
        if (now - _last_logging < 5.0)
            return;
        _last_logging = now;
    }
    else
    {
        ROS_ERROR_STREAM("[WAYPOINT_FOLLOW_SERVER] : control | " << NODE_EXECUTION_STATUS_STR[_blackboard->execution_status]);
        _lock_logging = _blackboard->execution_status != ERROR_MISSING_ODOMETRY;
    }
    std::string exec_status_str = _initial_zone_check_state ? NODE_EXECUTION_STATUS_STR[NODE_EXECUTION_STATUS::ERROR_OUTSIDE_SAFETY_ZONE] : NODE_EXECUTION_STATUS_STR[_blackboard->execution_status];
    ROS_INFO_STREAM("\nSTATE Server : "
                    << "\t State: " << NAVIGATION_STATE_STR[_state] << "\t Pause: " << (_pause ? "True" : "False") << "\nSTATE Blackboard : "
                    << "\t Reverse: " << (_blackboard->reverse ? "True" : "False") << "\t Complete: " << (_blackboard->complete ? "True" : "False") << "\t Execution State: " << exec_status_str << "\n"
                    << _navigation_controller->print_state());
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "navigation_server");
    ros::NodeHandle nh, pnh("~");
    WaypointFollowServer wps(nh, pnh);

    ros::spin();

    return 0;
}