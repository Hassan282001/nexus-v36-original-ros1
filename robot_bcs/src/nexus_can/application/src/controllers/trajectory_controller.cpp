#include "controllers/trajectory_controller.h"

TrajectoryController::TrajectoryController(ros::NodeHandle &nh, ros::NodeHandle &pnh, kaco::Core &core, const t_status_word_map &status_word_handlers, const t_interpolated_profile_map &interpolated_profiles, const int_map_type &id_to_index, const int_map_type &gear_map, const bool_map_type &polarity_map, const double_map_type &homing_map, const std::string &delta_frame_name, const std::string &delta_ee_name, const double &loop_rate, std::shared_ptr<CollisionCheck> collision_check, std::shared_ptr<std::mutex> collision_mtx)
    : ControllerBase(nh, pnh), m_core(core), m_status_word_handlers(status_word_handlers), m_interpolated_profiles(interpolated_profiles), m_id_to_index(id_to_index), m_loop_rate(loop_rate), m_gear_map(gear_map), m_polarity_map(polarity_map), m_homing_map(homing_map), m_delta_frame_name(delta_frame_name), m_delta_ee_name(delta_ee_name),
      m_action_server(nh, delta_frame_name + "_trajectory_action", boost::bind(&TrajectoryController::executeCB, this, _1), false),
      m_collision_checker(collision_check), m_collision_mtx(collision_mtx)
{
    m_print_gripper_feedback = m_pnh.param("print_gripper_feedback", false);
    m_trajectory_interface = std::make_shared<nexus_trajectory::TrajectoryInterface>(m_delta_frame_name);
    m_got_pose = false;
    m_moving = false;
    m_disable_gripper_commands = false;
    int_map_type::const_iterator it = m_id_to_index.begin();
    while (it != m_id_to_index.end())
    {
        m_converters[(*it).second] = std::make_shared<EnDat21_EncoderValue>(m_homing_map[(*it).first], m_gear_map[(*it).first], m_polarity_map[(*it).first]);
        ++it;
    }

    m_trajectory_interface->setConverterMap(m_converters);

    it = m_id_to_index.begin();
    while (it != m_id_to_index.end())
    {
        double v;
        m_interpolated_profiles[(*it).first]->getCurrentPosition(true, v);
        ++it;
    }
    ROS_INFO("[ControllerBase]: Got initial values for %s", m_delta_frame_name.c_str());

    std::string prefix;
    if (!getDeltaPrefix(m_pnh, m_delta_frame_name, prefix, "delta_topic_prefix"))
        throw std::runtime_error("getDeltaPrefix Failed for with delta_topic_prefix");

    m_pose_publisher = m_nh.advertise<geometry_msgs::Point>(prefix + "_delta_pose", 1);
    m_heartbeat_publisher = m_nh.advertise<std_msgs::Bool>(prefix + "/heartbeat", 1);
    m_j1_publisher = m_nh.advertise<std_msgs::Float64>(prefix + "_j1_encoder_value", 1);
    m_j2_publisher = m_nh.advertise<std_msgs::Float64>(prefix + "_j2_encoder_value", 1);
    m_j3_publisher = m_nh.advertise<std_msgs::Float64>(prefix + "_j3_encoder_value", 1);

    m_pnh.param<double>("trajectory_end_point_threshold", m_trajectory_end_point_threshold, 1e-3);
    m_trajectory_end_point_threshold = pow(m_trajectory_end_point_threshold, 2);

    m_pnh.param<double>("trajectory_spline_point_threshold", m_trajectory_spline_point_threshold, 2.5e-3);
    m_trajectory_spline_point_threshold = pow(m_trajectory_spline_point_threshold, 2);

    m_gripper_angle_publisher = m_nh.advertise<std_msgs::Float64>(prefix + "_gripper_pose", 1);

    m_q.setRPY(0, 0, 0);

    if (!getDeltaPrefix(m_pnh, m_delta_frame_name, prefix, "gripper_topic_prefix"))
        throw std::runtime_error("getDeltaPrefix Failed for with gripper_topic_prefix");

    ROS_INFO("[Controller]: %s: Connecting to Gripper Action Server...", m_delta_frame_name.c_str());
    m_gripper_client = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::GripperAction>>(prefix + "_gripper_action", true);
    m_gripper_client->waitForServer();
    ROS_INFO("[Controller]: %s: Connected to Gripper Action Server", m_delta_frame_name.c_str());

    ROS_INFO("[Controller]: %s: Connecting to Blow Action Server...", m_delta_frame_name.c_str());
    m_blow_client = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::BlowAction>>(prefix + "_blow_action", true);
    m_blow_client->waitForServer();
    ROS_INFO("[Controller]: %s: Connected to Blow Action Server", m_delta_frame_name.c_str());

    m_td4_codian = std::make_shared<TD4_Codian>(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>());
    m_retreive_thread_boolean = true;
    m_retreive_thread = std::make_shared<std::thread>(&TrajectoryController::retreiveThread, this);

    m_trigger_msg.cob_id = 0x500;
    m_trigger_msg.rtr = false;
    m_trigger_msg.len = 8;
    m_trigger_msg.data[0] = 0x00;
    m_trigger_msg.data[1] = 0x00;
    m_trigger_msg.data[2] = 0x00;
    m_trigger_msg.data[3] = 0x00;
    m_trigger_msg.data[4] = 0x00;
    m_trigger_msg.data[5] = 0x00;
    m_trigger_msg.data[6] = 0x00;
    m_trigger_msg.data[7] = 0x00;

    assert(m_trajectory_interface != nullptr);
    m_trajectory_interface->setCollisionChecker(m_collision_checker);

    while (!m_got_pose)
    {
        ROS_WARN("Waiting to retreive pose before initializing collision check");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (m_num_joints > 3)
    {
        //if ((fabs(m_gripper_position_rad) > 1.25 * pi_div_2))
        //{
        //    ROS_ERROR("Gripper currently out of home range for %s! We will set it to default", m_delta_frame_name.c_str());
            m_converters[3]->updateHomePosition(m_gripper_pos_enc);
        //}
    
    }
    else
    {
        m_disable_gripper_commands = true;
    }
    
    Vec3 pose;
    {
        std::lock_guard<std::mutex> lck(m_pose_mutex);
        pose = m_pose;
    }

    m_collision_ready = m_collision_checker->registerController(pose, m_delta_frame_name, m_collision_index);
    m_trajectory_interface->setCollisionCheckConfig(m_collision_index);
    m_trajectory_interface->setCollisionMutex(m_collision_mtx);

    if (!m_trajectory_interface->preparteBaseDeltaTransformation())
        ROS_ERROR("cannot transform base to delta");

    ROS_INFO("[TrajectoryController]: Initialized!");
}

TrajectoryController::~TrajectoryController()
{
    m_action_server.shutdown();
    m_wait_thread_interrupt = true;
    for (size_t i = 0; i < m_wait_threads.size(); i++)
    {
        if (m_wait_threads[i]->joinable())
            m_wait_threads[i]->join();
    }
    m_wait_threads.clear();
    m_retreive_thread_boolean = false;
    if (m_retreive_thread->joinable())
        m_retreive_thread->join();
}

void TrajectoryController::setTimeout(const double &timeout)
{
    m_timeout = timeout;
}

bool TrajectoryController::pushBytes(nexus_types::Trajectory &deploy_trajectory, const std::vector<uint8_t> &indices_to_include)
{

    for (auto p : m_interpolated_profiles)
    {
        assert(p.second != nullptr);
        p.second->prepare();
    }

    size_t traj_size = m_trajectory_interface->getTrajectorySize(deploy_trajectory);
    if (traj_size < 1)
        return false;

    double *pvt[3];

    m_trajectory_interface->assertValidIndex(deploy_trajectory, traj_size - 1);

    for (size_t i = 0; i < traj_size; i++)
    {
        int_map_type::const_iterator it = m_id_to_index.begin();
        while (it != m_id_to_index.end())
        {

            if (std::count(indices_to_include.begin(), indices_to_include.end(), it->second))
            {
                m_trajectory_interface->accessTrajectory(deploy_trajectory, i, (*it).second, pvt);
                m_interpolated_profiles[(*it).first]->pushBytes(pvt, uint8_t(i));
            }

            ++it;
        }
    }

    return true;
}

bool TrajectoryController::send(const std::vector<uint8_t> &indices_to_include, bool publish_termination_time)
{

    int_map_type::iterator it = m_id_to_index.begin();

    while (it != m_id_to_index.end())
    {
        if (!m_interpolated_profiles[(*it).first]->isEnabled())
        {
            ROS_WARN("Node %u is not enabled", (*it).first);
            return false;
        }
        ++it;
    }

    it = m_id_to_index.begin();
    while (it != m_id_to_index.end())
    {

        if (std::count(indices_to_include.begin(), indices_to_include.end(), it->second))
        {
            assert(m_interpolated_profiles[(*it).first] != nullptr);
            m_interpolated_profiles[(*it).first]->send_trajectory();
        }

        ++it;
    }

    m_wait_thread_interrupt = false;
    m_wait_threads.clear();
    m_timeout_flags.clear();

    it = m_id_to_index.begin();
    while (it != m_id_to_index.end())
    {

        if (std::count(indices_to_include.begin(), indices_to_include.end(), it->second))
        {
            m_timeout_flags.push_back(std::make_shared<bool>(false));
            m_wait_threads.push_back(std::make_shared<std::thread>(&TrajectoryController::waitThread, this, ((*it).first), m_timeout_flags.back()));
        }
        ++it;
    }

    m_moving = true;
    m_core.send(m_trigger_msg);
    if (publish_termination_time)
        m_trajectory_start_time = ros::Time::now().toSec();
    return true;
}

void TrajectoryController::waitPadTime(double wait_time_thread_pad) // has to be in ms
{
    std::unique_lock<std::mutex> lk(m_cv_mutex);
    auto now = std::chrono::system_clock::now();
    m_cv.wait_until(lk, now + std::chrono::milliseconds(static_cast<int>(wait_time_thread_pad * 1000)), [this]()
                    { return this->m_optional_condition == true; });
}

bool TrajectoryController::checkThreshold(const Vec3 &to, const double &threshold)
{
    Vec3 d;
    {
        std::lock_guard<std::mutex> lk(m_pose_mutex);
        d = to - m_pose;
    }
    return d.norm_squared() < threshold;
}

void TrajectoryController::monitorTarget(const Vec3 &to)
{
    while (!m_monitor_target_thread_boolean)
    {
        std::this_thread::sleep_for (std::chrono::milliseconds(10));

        if (checkThreshold(to, m_trajectory_end_point_threshold))
        {
            m_optional_condition = true;
            m_cv.notify_all();
            break;
        }
    }
}

void TrajectoryController::waitGripperTime(
                    const STITCH_INFO& stitch_info, 
                    bool trigger_gripper, 
                    const double time_gripper_offset, 
                    bool open_gripper, const double time_open_gripper_offset_percentage, 
                    bool publish_termination_time, 
                    bool use_blow, double blow_time, double time_blow_offset,
                    bool final_duration
                    )
{
    if (!trigger_gripper && !open_gripper && !publish_termination_time)
    {
        return;
    }

    double t_close;
    if (trigger_gripper || open_gripper || publish_termination_time)
    {
        if (time_gripper_offset > stitch_info.duration_spline)
        {
            t_close = stitch_info.duration_spline;
            ROS_ERROR("Duration Spline smaller than gripper time offset!");
        }
        else if (time_gripper_offset < 0)
        {
            t_close = stitch_info.duration_spline;
            ROS_ERROR("time gripper offset less than zero!");
        }
        else
        {
            t_close = stitch_info.duration_spline - time_gripper_offset;
        }
    }

    double t_open;

    if (open_gripper)
    {
        if (time_open_gripper_offset_percentage < 0)
        {
            ROS_ERROR("time open gripper offset less than zero!");
            if (final_duration)
            {
                t_open = stitch_info.duration_final * 0.8;
            }
            else
            {
                t_open = stitch_info.duration_spline / 2;
            }
        }
        else if (time_open_gripper_offset_percentage > 1)
        {
            ROS_ERROR("time open gripper offset greater than one!");
            if (final_duration)
            {
                t_open = stitch_info.duration_final * 0.8;
            }
            else
            {
                t_open = stitch_info.duration_spline / 2;
            }
        }
        else
        {
            if (final_duration)
            {
                t_open = stitch_info.duration_final - time_open_gripper_offset_percentage;
            }
            else
            {
                t_open = stitch_info.duration_spline - time_open_gripper_offset_percentage;
            }
            
        }

        if (!final_duration)
        {
            if ((t_open > t_close) && trigger_gripper)
            {
                ROS_ERROR("Logic Error: t_open should never be bigger than t_close");
                t_open = t_close - 0.075;
                if (t_open < 0)
                {
                    ROS_ERROR("Logic Error: t_open is < 0 after modification");
                    t_open = 0;    
                }
            }
        }
        
    }

    double t_blow;
    if (use_blow)
    {
        if (open_gripper)
        {
            t_blow = t_open - time_blow_offset;
            if (t_blow < 0)
            {
                ROS_ERROR("Computed t_blow less than 0");
                t_blow = 0;
            }
            else if (t_blow >= stitch_info.duration_final)
            {
                ROS_ERROR("Computed t_blow greater than full trajectory, setting to t_open");
                t_blow = t_open;
            }
        }
        else
        {
            ROS_ERROR("Blow without opening is not supported");
            use_blow = false;
        }
    
    }

    int close_time = static_cast<int>(t_close*1000);
    int open_time = static_cast<int>(t_open*1000);
    int blow_trigger_time = static_cast<int>(t_blow*1000);
    auto start = std::chrono::high_resolution_clock::now();
    
    bool open_elapsed = false;
    bool close_elapsed = false;
    bool blow_elapsed = false;

    while (!m_gripper_thread_boolean)
    {
        auto t_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now()-start);
        if (trigger_gripper || publish_termination_time) close_elapsed = t_elapsed.count() > close_time;
        if (open_gripper) open_elapsed = t_elapsed.count() > open_time;
        if (use_blow) blow_elapsed = t_elapsed.count() > blow_trigger_time;

        if (blow_elapsed && use_blow)
        {
            nexus_action_service_definition::BlowGoal goal;
            goal.blow = true;
            goal.time = blow_time;
            goal.stop_eventual = true;
            m_blow_client->sendGoal(goal);
            use_blow = false;
        }

        if (open_elapsed && open_gripper)
        {
            nexus_action_service_definition::GripperGoal goal;
            goal.close = false;
            m_gripper_client->sendGoal(goal);    
            open_gripper = false;
        }

        if (close_elapsed && trigger_gripper)
        {
            nexus_action_service_definition::GripperGoal goal;
            goal.close = true;
            m_gripper_client->sendGoal(goal);    
            trigger_gripper = false;
        }

        if (close_elapsed && publish_termination_time)
        {
            m_goal_reached_time = ros::Time::now().toSec();
        }

        if (!trigger_gripper && !open_gripper && !use_blow) return;
        
    }

    if (open_gripper)
    {
        nexus_action_service_definition::GripperGoal goal;
        goal.close = false;
        m_gripper_client->sendGoal(goal);    
        open_gripper = false;
    }

    return;
}

bool TrajectoryController::wait(const STITCH_INFO& stitch_info, 
                    double wait_time_thread_pad, bool trigger_gripper, 
                    bool publish_termination_time, const double time_gripper_offset, 
                    bool open_gripper, const double time_open_gripper_offset_percentage, 
                    bool use_blow, const double blow_time, double time_blow_offset,
                    bool final_duration)
{

    m_gripper_thread_boolean = false;
    
    std::thread t_gripper_time_trigger; 
    t_gripper_time_trigger = std::thread(&TrajectoryController::waitGripperTime, this, stitch_info, trigger_gripper, time_gripper_offset, open_gripper, time_open_gripper_offset_percentage, publish_termination_time, use_blow, blow_time, time_blow_offset, final_duration);

    for (size_t i = 0; i < m_wait_threads.size(); i++){
        if (m_wait_threads[i]->joinable())
            m_wait_threads[i]->join();
    }
    
    m_gripper_thread_boolean = true;
    if (t_gripper_time_trigger.joinable()) t_gripper_time_trigger.join();
    
    m_wait_threads.clear();

    bool s = std::all_of(m_timeout_flags.begin(), m_timeout_flags.end(), [](std::shared_ptr<bool> v){return !(*v);});
    m_timeout_flags.clear();

    if (!s)
    {
        m_moving = false;
        return s;
    }

    if (!checkThreshold(stitch_info.to_final, m_trajectory_end_point_threshold))
    {
        m_optional_condition = false;
        std::thread t1(&TrajectoryController::waitPadTime, this, wait_time_thread_pad);
        m_monitor_target_thread_boolean = false;
        std::thread t2(&TrajectoryController::monitorTarget, this, stitch_info.to_final);
        if (t1.joinable())
            t1.join();
        m_monitor_target_thread_boolean = true;
        if (t2.joinable())
            t2.join();
    }

    m_moving = false;
    return s;
}

void TrajectoryController::waitThread(uint8_t id, std::shared_ptr<bool> timeout)
{

    assert(m_status_word_handlers[id] != nullptr);

    m_status_word_handlers[id]->waitForUnSetTarget(1.0);

    if (m_wait_thread_interrupt)
        return;

    if (!m_status_word_handlers[id]->waitForSetTarget(m_timeout))
    {
        ROS_WARN_STREAM("[ControllerBase]: Trajectory Timeout");
        (*timeout) = true;
        return;
    };

    (*timeout) = false;
    return;
}

void TrajectoryController::waitForStop()
{
    while (m_moving)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return;
}

bool TrajectoryController::isStop()
{
    return !m_moving;
}

void TrajectoryController::retreiveThread()
{

    if (!m_retreive_thread_boolean)
        return;

    double j1, j2, j3;
    bool b1 = false;
    bool b2 = false;
    bool b3 = false;
    bool b4 = false;

    m_num_joints = m_id_to_index.size();

    if (m_num_joints < 3) throw std::runtime_error("number of joints should never be < 3");
    int_map_type::const_iterator it = m_id_to_index.begin();

    ros::Rate rate(m_loop_rate);
    while (ros::ok())
    {

        if (!m_retreive_thread_boolean)
            return;

        it = m_id_to_index.begin();
        while (it != m_id_to_index.end())
        {
            if ((*it).second == 0)
            {
                b1 = m_interpolated_profiles[(*it).first]->getCurrentPosition(false, j1);
            }
            else if ((*it).second == 1)
            {
                b2 = m_interpolated_profiles[(*it).first]->getCurrentPosition(false, j2);
            }
            else if ((*it).second == 2)
            {
                b3 = m_interpolated_profiles[(*it).first]->getCurrentPosition(false, j3);
            }
            else if ((*it).second == 3)
            {
                b4 = m_interpolated_profiles[(*it).first]->getCurrentPosition(false, m_gripper_pos_enc);
            }
            else
            {
                throw std::runtime_error("[DefaultTrajectoryController]: [retreiveThread]: unsupported index");
            }
            ++it;
        }

        if (m_num_joints == 3)
        {
            if (!(b1 && b2 && b3))
            {
                //ROS_WARN_THROTTLE(2.0, "not all positions retreived %d %d %d", b1, b2, b3);
                rate.sleep();
                continue;
            }
        }
        else
        {
            if (!(b1 && b2 && b3 && b4))
            {
                //ROS_WARN_THROTTLE(2.0, "not all positions retreived %d %d %d %d", b1, b2, b3, b4);
                rate.sleep();
                continue;
            }
        }

        if (m_print_gripper_feedback)
            ROS_INFO_STREAM(m_delta_frame_name.c_str() << std::fixed << " gripper fbck: " << m_gripper_pos_enc);

        std_msgs::Float64 msg;
        msg.data = j1;
        m_j1_publisher.publish(msg);

        msg.data = j2;
        m_j2_publisher.publish(msg);

        msg.data = j3;
        m_j3_publisher.publish(msg);

        it = m_id_to_index.begin();
        while (it != m_id_to_index.end())
        {
            if ((*it).second == 0)
            {
                m_converters[(*it).second]->countToRad(j1);
            }
            else if ((*it).second == 1)
            {
                m_converters[(*it).second]->countToRad(j2);
            }
            else if ((*it).second == 2)
            {
                m_converters[(*it).second]->countToRad(j3);
            }
            else if ((*it).second == 3)
            {
                double gripper_pos_enc = m_gripper_pos_enc;
                m_converters[(*it).second]->countToRad(gripper_pos_enc);
                m_gripper_position_rad = gripper_pos_enc;
                std_msgs::Float64 msg;
                msg.data = m_gripper_position_rad;
                m_gripper_angle_publisher.publish(msg);
                
            }
            ++it;
        }

        bool ret;
        Vec3 pose;
        ret = m_td4_codian->forward_kinematics(Vec3(j1, j2, j3), pose);

        if (!ret)
        {
            ROS_FATAL_STREAM("[Controller Base]: Invalid Forward Kinematics");
        }
        else
        {
            {
                std::lock_guard<std::mutex> lck(m_pose_mutex);
                m_pose = pose;
            }

            m_got_pose = true;
            geometry_msgs::Point pose_msg;
            pose_msg.x = pose[0];
            pose_msg.y = pose[1];
            pose_msg.z = pose[2];
            m_pose_publisher.publish(pose_msg);

            std_msgs::Bool bool_msg;
            m_heartbeat_publisher.publish(bool_msg);
            m_tf_br.sendTransform(tf::StampedTransform(tf::Transform(m_q, tf::Vector3(pose[0], pose[1], pose[2])), ros::Time::now(),
                                                       m_delta_frame_name, m_delta_ee_name));
        }

        rate.sleep();
    }
}

void TrajectoryController::startActionServer()
{
    m_action_server.start();
}

bool TrajectoryController::checkVelocityAcceleration(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    if (goal->max_velocity.size() != 3)
    {
     
        m_action_result.abort_condition = _abort_conditions_.MAX_VELOCITY_VECTOR_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    if (goal->max_acceleration.size() != 3)
    {

        m_action_result.abort_condition = _abort_conditions_.MAX_ACCELERATION_VECTOR_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    for (const auto &i : goal->max_velocity)
    {
        if (i <= 0)
        {
            m_action_result.abort_condition = _abort_conditions_.MAX_VELOCITY_VALUE_INVALID;
            m_action_server.setAborted(m_action_result);
            return false;
        }
    }

    for (const auto &i : goal->max_acceleration)
    {
        if (i <= 0)
        {
            m_action_result.abort_condition = _abort_conditions_.MAX_ACCELERATION_VALUE_INVALID;
            m_action_server.setAborted(m_action_result);
            return false;
        }
    }

    return true;
}

bool TrajectoryController::checkProfileParameters(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, int& resolution)
{
    resolution = goal->resolution;
    if (!checkVelocityAcceleration(goal))
    {
        return false;
    } 
        
    if (goal->resolution <= 2)
    {
        m_action_result.abort_condition = _abort_conditions_.RESOLUTION_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    return true;
    
}

bool TrajectoryController::checkProjectionParameters(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    if (goal->twist_resolution <= 2)
    {
        m_action_result.abort_condition = _abort_conditions_.RESOLUTION_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    if (goal->twist_base.size() != 6)
    {
        m_action_result.abort_condition = _abort_conditions_.TWIST_VECTOR_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    if (goal->projection_time <= 0)
    {
        m_action_result.abort_condition = _abort_conditions_.PROJECTION_TIME_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    if ( 
        goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP)
    {
        if (goal->go_up_resolution <= 2)
        {
            m_action_result.abort_condition = _abort_conditions_.RESOLUTION_INVALID;
            m_action_server.setAborted(m_action_result);
            return false;
        }

        if (goal->go_up_height_z <= 0)
        {
            m_action_result.abort_condition = _abort_conditions_.GO_UP_HEIGHT_INVALID;
            m_action_server.setAborted(m_action_result);
            return false;
        }
    }

    return true;
}

bool TrajectoryController::checkGripperParameters(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    if ((goal->gripper_pad < 0) || (goal->gripper_pad > 1))
    {
        m_action_result.abort_condition = _abort_conditions_.GRIPPER_PAD_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    return true;
}


bool TrajectoryController::getControlPoints(std::vector<Vec3>& control_points, const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    
    if (goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE
        || goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST
        || goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP
        || goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP
    )
    {
        nexus_trajectory::getRegularSpline(control_points, m_working_pose, Vec3(goal->x, goal->y, goal->z) );
        
    }
    else if (goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC ||
             goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST
    )
    {

        if (goal->parabolic_offset < 0)
        {
            m_action_result.abort_condition = _abort_conditions_.PARABOLIC_OFFSET_INVALID;
            m_action_server.setAborted(m_action_result);
            return false;    
        }
        
        nexus_trajectory::getRegularParabolic(control_points, m_working_pose, Vec3(goal->x, goal->y, goal->z), goal->parabolic_offset);
    
    }

    return true;  
    
}


bool TrajectoryController::populateSingleStageTrajectory(
    nexus_types::Trajectory& deploy_trajectory, 
    uint8_t& abort_condition,
    const std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>& orders,
    const Vec3& from,
    const Vec3& to)
{
    assert (orders.size() == 1);
    bool ret = m_trajectory_interface->get_trajectory(deploy_trajectory, from, to, abort_condition, orders[0]);
    return ret;
}


bool TrajectoryController::populateThreeStageTrajectory(
    nexus_types::Trajectory& deploy_trajectory, 
    uint8_t& abort_condition,
    const std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>& orders,
    const Vec3& from,
    const Vec3& to,
    const double& go_up_height_x,
    const double& go_up_height_y,
    const double& go_up_height_z,
    const int& go_up_resolution)
{
    assert (orders.size() == 3);
    bool ret = m_trajectory_interface->get_trajectory(deploy_trajectory, from, to, abort_condition, orders[0]);
    
    if (ret) 
    {
        m_trajectory_interface->setParameterizeResolution(go_up_resolution);
        m_trajectory_interface->setLineSpaceConfig(go_up_resolution);  
    
        Vec3 final_pos(deploy_trajectory.getFinalPosition());
        final_pos += Vec3(go_up_height_x, go_up_height_y, go_up_height_z);

        nexus_types::Trajectory stitched_trajectory;
        ret = m_trajectory_interface->get_trajectory(stitched_trajectory, deploy_trajectory.getFinalPosition(), final_pos, abort_condition, orders[1]);
        
        if (ret)
        {
            m_trajectory_interface->stitch_trajectories(deploy_trajectory, stitched_trajectory);
            ret = m_trajectory_interface->get_trajectory(deploy_trajectory, Vec3(), Vec3(), abort_condition, orders[2]);
        }
    }

    return ret;
}

void TrajectoryController::sendAndWait(const Vec3& to, const std::vector<uint8_t>& indices, PROCESSING_ORDER order, const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{

    uint8_t abort_condition;
    bool ret;
    STITCH_INFO stitch_info;

    nexus_types::Trajectory deploy_trajectory;
    bool single_trajectory;

    switch (order)
    {
        case PROCESSING_ORDER::SPLINE_COLLISION:
        case PROCESSING_ORDER::SPLINE:
        case PROCESSING_ORDER::STRAIGHT_COLLISION:
        case PROCESSING_ORDER::STRAIGHT:
        case PROCESSING_ORDER::GRIPPER_ONLY:
            single_trajectory = true;
            break;
        case PROCESSING_ORDER::SPLINE_STITCH_CONSTANT:
        case PROCESSING_ORDER::SPLINE_STITCH_CONSTANT_COLLISION:        
        case PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP:
        case PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP_COLLISION:
        case PROCESSING_ORDER::SPLINE_UP_COLLISION:
        case PROCESSING_ORDER::SPLINE_UP:
            single_trajectory = false;
            break;
        default:
            throw std::runtime_error("Unknown Processing Order");
    }

    switch (order)
    {
        case PROCESSING_ORDER::SPLINE_COLLISION:
        case PROCESSING_ORDER::SPLINE:
        case PROCESSING_ORDER::STRAIGHT_COLLISION:
        case PROCESSING_ORDER::STRAIGHT:
        case PROCESSING_ORDER::GRIPPER_ONLY:
        case PROCESSING_ORDER::SPLINE_STITCH_CONSTANT:
        case PROCESSING_ORDER::SPLINE_STITCH_CONSTANT_COLLISION:
        
            ret = populateSingleStageTrajectory(
                deploy_trajectory, 
                abort_condition,
                m_processing_order_map[order],
                m_working_pose,
                to);
             
            break;
        
        case PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP:
        case PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP_COLLISION:
        case PROCESSING_ORDER::SPLINE_UP:
        case PROCESSING_ORDER::SPLINE_UP_COLLISION:

            ret = populateThreeStageTrajectory(
                deploy_trajectory, 
                abort_condition,
                m_processing_order_map[order],
                m_working_pose,
                to, 
                goal->go_up_height_x, 
                goal->go_up_height_y, 
                goal->go_up_height_z, 
                goal->go_up_resolution);
            
            break;
        default:
            throw std::runtime_error("Unknown Processing Order");
    }

    m_action_result.abort_condition = abort_condition;
    
    if (!ret)
    {
        m_action_server.setAborted(m_action_result);
        return;
    }

    if (ret) 
    {
        if (deploy_trajectory.hasSplinePosition()) 
        {
            stitch_info.to_spline = deploy_trajectory.getSplinePosition();
            if (!(deploy_trajectory.hasSplineDuration())) throw std::logic_error("Must have spline duration");
            stitch_info.duration_spline = deploy_trajectory.getSplineDuration();
        }
        
        if (deploy_trajectory.hasFinalPosition()) 
        {
            stitch_info.to_final = deploy_trajectory.getFinalPosition();
            if (!(deploy_trajectory.hasTotalDuration())) throw std::logic_error("Must have total duration");
            stitch_info.duration_final = deploy_trajectory.getTotalDuration();
        }
        
    }

    m_action_result.tx_spline = stitch_info.to_spline[0];
    m_action_result.ty_spline = stitch_info.to_spline[1];
    m_action_result.tz_spline = stitch_info.to_spline[2];

    m_action_result.tx_final = stitch_info.to_final[0];
    m_action_result.ty_final = stitch_info.to_final[1];
    m_action_result.tz_final = stitch_info.to_final[2];

    if (goal->dry_run)
    {
        if (!ret)
        {
            m_action_server.setAborted(m_action_result);
        }
        else
        {
            m_action_server.setSucceeded(m_action_result);
        }
        return;
    }
    
    setTimeout(deploy_trajectory.getTotalDuration()*3 + goal->wait_time_thread_pad);
    
    if (!pushBytes(deploy_trajectory, indices))
    {
        m_action_result.abort_condition = _abort_conditions_.TRAJECTORY_SIZE_INVALID;
        m_action_server.setAborted(m_action_result);
        return;
    }
    
    bool enabled = send(indices, goal->publish_termination_time);
    if (!enabled) {
        m_action_result.abort_condition = _abort_conditions_.AXIS_NOT_ENABLED;
        m_action_server.setAborted(m_action_result);
        return;
    }

    bool success = wait(stitch_info, 
                    goal->wait_time_thread_pad, goal->trigger_gripper, 
                    (goal->publish_termination_time && !single_trajectory), goal->time_gripper_offset, 
                    goal->open_gripper, goal->time_open_gripper_offset_percentage, 
                    goal->use_blow, goal->blow_time, goal->time_blow_offset,
                    goal->final_duration);
    
    if (!success)
    {
        m_action_result.abort_condition = _abort_conditions_.TIMEOUT_ON_TARGET_REACHED;
        m_action_server.setAborted(m_action_result);
    }
    else
    {
        
        if (goal->publish_termination_time && 
            single_trajectory)
        {
            double now = ros::Time::now().toSec();
            m_action_result.elapsed = now - m_trajectory_start_time;
            m_action_result.start_time = m_trajectory_start_time;
            m_action_result.end_time = now;
        }
        else if (goal->publish_termination_time && !single_trajectory)
        {
            m_action_result.elapsed = m_goal_reached_time - m_trajectory_start_time;
            m_action_result.start_time = m_trajectory_start_time;
            m_action_result.end_time = m_goal_reached_time;
        }        
        
        m_action_server.setSucceeded(m_action_result);
    }
    
    return;
}

bool TrajectoryController::prepare_project(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    if (!checkProjectionParameters(goal))
    {
        return false;
    }
    Eigen::VectorXd twist(6);
    twist << goal->twist_base[0], goal->twist_base[1], goal->twist_base[2], goal->twist_base[3], goal->twist_base[4], goal->twist_base[5];

    double t_acc = 0.25 * goal->projection_time;
    m_trajectory_interface->setTwistGripperConfig(twist, goal->projection_time, goal->twist_resolution, t_acc);
    return true;
}


bool TrajectoryController::getControlFromProvided(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, std::vector<Vec3>& control_points)
{
    if (goal->control_points.arrays.size() < 2)
    {
        ROS_FATAL("Insufficient control points provided!");
        m_action_result.abort_condition = _abort_conditions_.CONTROL_POINTS_INVALID;
        m_action_server.setAborted(m_action_result);
        return false;
    }

    for (const auto& cp : goal->control_points.arrays)
    {
        if (cp.array.size() != 3)
        {
            ROS_FATAL("Invalid dimension of control point provided!");
            m_action_result.abort_condition = _abort_conditions_.CONTROL_POINTS_INVALID;
            m_action_server.setAborted(m_action_result);
            return false;
        }
        
        control_points.push_back(Vec3(cp.array[0], cp.array[1], cp.array[2]));
    
    }

    return true;
}

void TrajectoryController::limitGripper(double &gripper_target, const double &requested_target)
{
    if (requested_target > pi_div_2_plus_third)
    {
        gripper_target = pi_div_2_plus_third;
        ROS_WARN("Provided gripper angle exceeds limit %f", requested_target);
    }
    else if (requested_target < -pi_div_2_plus_third)
    {
        gripper_target = -pi_div_2_plus_third;
        ROS_WARN("Provided gripper angle dexceeds limit %f", requested_target);
    }
    else
    {
        gripper_target = requested_target;
    }
}

bool TrajectoryController::prepare_move(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    int resolution;
    if (!checkProfileParameters(goal, resolution)) return false;
    
    std::vector<double> max_velocity;
    std::vector<double> max_acceleration;

    m_trajectory_interface->setParameterizeConfig(goal->max_velocity, goal->max_acceleration, resolution);
    
    std::vector<Vec3> control_points;

    if (goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE || 
        goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST ||
        goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP ||
        goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP || 
        goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC ||
        goal->profile == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST)
    {
        if (goal->control_points.arrays.size() > 0)
        {
            if (!getControlFromProvided(goal, control_points))
            {
                return false;
            }
            
        }
        else
        {
            if (!getControlPoints(control_points, goal))
                return false;
        }
    }

    switch (goal->profile)
    {
    
        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE:
        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST:
        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP:
        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP:
        case nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC: 
        case nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST: 
            m_trajectory_interface->setSplineConfig(control_points, resolution);
            break;
        case nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT:
            m_trajectory_interface->setLineSpaceConfig(resolution);    
            break;

        default:
            m_action_result.abort_condition = _abort_conditions_.INVALID_PROFILE_TYPE;
            m_action_server.setAborted(m_action_result);
            return false;

    }

    return true;

}

void TrajectoryController::move(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, const std::vector<uint8_t>& indices)
{
    
    if (!prepare_move(goal)) return;

    PROCESSING_ORDER order;

    switch (goal->profile)
    {
        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST:
        case nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST:
            if (!prepare_project(goal)) return;

            if (goal->collision_avoidance)
            {
                m_trajectory_interface->setCollisionJustUpdate(false);
            }
            else
            {
                m_trajectory_interface->setCollisionJustUpdate(true);
            }

            if (m_collision_ready)
            {
                order = PROCESSING_ORDER::SPLINE_STITCH_CONSTANT_COLLISION;
            }
            else
            {
                order = PROCESSING_ORDER::SPLINE_STITCH_CONSTANT;
            }

            break;

        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP:
            
            if (goal->collision_avoidance)
            {
                m_trajectory_interface->setCollisionJustUpdate(false);
            }
            else
            {
                m_trajectory_interface->setCollisionJustUpdate(true);
            }

            if (m_collision_ready)
            {
                order = PROCESSING_ORDER::SPLINE_UP_COLLISION;
            }
            else
            {
                order = PROCESSING_ORDER::SPLINE_UP;
            }

            break;

        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP:
            if (!prepare_project(goal)) return;

            if (goal->collision_avoidance)
            {
                m_trajectory_interface->setCollisionJustUpdate(false);
            }
            else
            {
                m_trajectory_interface->setCollisionJustUpdate(true);
            }

            if (m_collision_ready)
            {
                order = PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP_COLLISION;
            }
            else
            {
                order = PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP;
            }

            break;

        case nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE:
        case nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC:

            if (goal->collision_avoidance)
            {
                m_trajectory_interface->setCollisionJustUpdate(false);
            }
            else
            {
                m_trajectory_interface->setCollisionJustUpdate(true);
            }

            if (m_collision_ready)
            {
                order = PROCESSING_ORDER::SPLINE_COLLISION;
            }
            else
            {
                order = PROCESSING_ORDER::SPLINE;
            }

            break;
        
        case nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT:
            if (goal->collision_avoidance)
            {
                m_trajectory_interface->setCollisionJustUpdate(false);
            }
            else
            {
                m_trajectory_interface->setCollisionJustUpdate(true);
            }

            if (m_collision_ready)
            {
                order = PROCESSING_ORDER::STRAIGHT_COLLISION;
            }
            else
            {
                order = PROCESSING_ORDER::STRAIGHT;
            }
            break;

    }

    Vec3 to = Vec3(goal->x, goal->y, goal->z);
    sendAndWait(to, indices, order, goal);
    
}

void TrajectoryController::move_gripper(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, const std::vector<uint8_t>& indices)
{
    
    double gripper_target;
    limitGripper(gripper_target, goal->gripper_target);

    m_trajectory_interface->setGripperConfig(goal->max_gripper_acceleration);
    m_trajectory_interface->setGripperPositions(m_gripper_position_rad, gripper_target);
    m_trajectory_interface->setGripperPaddingValue(goal->gripper_pad);

    move(goal, indices);
}

void TrajectoryController::gripper_only(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    
    double gripper_target;
    limitGripper(gripper_target, goal->gripper_target);

    m_trajectory_interface->setGripperConfig(goal->max_gripper_acceleration, goal->resolution);
    m_trajectory_interface->setGripperPositions(m_gripper_position_rad, gripper_target);
    PROCESSING_ORDER order = PROCESSING_ORDER::GRIPPER_ONLY;
    Vec3 to = m_working_pose;
    sendAndWait(to, {3}, order, goal);
    
}

void TrajectoryController::executeCB(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{
    
    if (!m_got_pose)
    {
       ROS_ERROR_STREAM("[TrajectoryControllerInterface]: has not received pose!!!");
        return;
    }

    {
        std::lock_guard<std::mutex> lck(m_pose_mutex);
        m_working_pose = m_pose;
    }

    m_trajectory_interface->setExhaustiveDebug(goal->exhaustive_debug);
    m_trajectory_interface->setTimeDebug(goal->time_debug);
    m_trajectory_interface->checkWorkingArea(goal->check_working_area);
    
    switch (goal->sequence)
    {
    
        case nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE:
            m_trajectory_interface->setIncludeGripper(false);
            move(goal, {0, 1, 2});
            break;
        
        case nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE_GRIPPER:
            if (m_disable_gripper_commands)
            {
                ROS_WARN("Gripper was disabled! Resorting to regular move profile");
                m_trajectory_interface->setIncludeGripper(false);
                move(goal, {0, 1, 2});
                break;
            }
            else
            {
                m_trajectory_interface->setIncludeGripper(true);
                move_gripper(goal, {0, 1, 2, 3});
                break;
            }
            
        case nexus_action_service_definition::TrajectoryGoal::TYPE_GRIPPER_ONLY:
            if (m_disable_gripper_commands)
            {
                
                m_action_result.abort_condition = _abort_conditions_.GRIPPER_DISABLED;
                m_action_server.setAborted(m_action_result);
                return;
            }
            else
            {
                m_trajectory_interface->setIncludeGripper(true);
                gripper_only(goal);
                break;
            }
            
        default:
            m_action_result.abort_condition = _abort_conditions_.INVALID_SEQUENCE_TYPE;
            m_action_server.setAborted(m_action_result);
            return;
    }

    return;
}
