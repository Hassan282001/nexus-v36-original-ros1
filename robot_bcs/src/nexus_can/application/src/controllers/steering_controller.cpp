#include "controllers/linak_group_controller.h"
#include "ros_bridge/get_prefix.h"

SteeringController::SteeringController(ros::NodeHandle &nh, ros::NodeHandle &pnh, const string_key_map_type &trajectory_map, const t_linak_profile_map &profiles, const bool_map_type &polarity_map, const double_map_type &stroke_map, const double &loop_rate)
    : LINAKGroupController(nh, pnh, trajectory_map), m_profiles(profiles), m_loop_rate(loop_rate), m_polarity_map(polarity_map), m_stroke_map(stroke_map)
{

    std::string topic_prefix, target_sub_topic;
    std::vector<std::string> keys = {"fr_r", "fl_r", "bl_r", "br_r"};

    for (const std::string &key : keys)
    {
        string_key_map_type::iterator it = m_trajectory_map.find(key);
        if (it == m_trajectory_map.end())
        {
            throw std::runtime_error("We do not have " + key + " in trajectory map");
        }

        topic_prefix = getTopicPrefix(m_pnh, it->second);
        target_sub_topic = topic_prefix + "/command";

        if (key == "fr_r")
        {
            m_fr_sub.subscribe(m_nh, target_sub_topic, 1);
        }
        else if (key == "fl_r")
        {
            m_fl_sub.subscribe(m_nh, target_sub_topic, 1);
        }
        else if (key == "bl_r")
        {
            m_bl_sub.subscribe(m_nh, target_sub_topic, 1);
        }
        else if (key == "br_r")
        {
            m_br_sub.subscribe(m_nh, target_sub_topic, 1);
        }
    }

    m_control_loop_boolean = true;
    m_sec_idle = 1.0;

    if (m_pnh.hasParam("linak_offset_map"))
    {

        std::map<std::string, double> map_temp;
        m_pnh.getParam("linak_offset_map", map_temp);

        std::map<std::string, double>::const_iterator mt_it = map_temp.begin();
        while (mt_it != map_temp.end())
        {
            if ((*mt_it).first == "fr_r" || (*mt_it).first == "fl_r" || (*mt_it).first == "bl_r" || (*mt_it).first == "br_r")
            {
                m_offset_map[(*mt_it).first] = (*mt_it).second;
            }
            else
            {
                throw std::runtime_error("invalid key in linak_offset_map");
            }
            ++mt_it;
        }
    }
    else
    {
        m_offset_map["fr_r"] = 0;
        m_offset_map["fl_r"] = 0;
        m_offset_map["bl_r"] = 0;
        m_offset_map["br_r"] = 0;
    }

    m_control_loop_thread = std::thread(&SteeringController::controlLoop, this);

    m_exact_synchronizer = new message_filters::Synchronizer<m_exact_policy>(m_exact_policy(5), m_fr_sub, m_fl_sub, m_bl_sub, m_br_sub);
    m_exact_synchronizer->registerCallback(boost::bind(&SteeringController::steeringCallback, this, _1, _2, _3, _4));

    ros::NodeHandle dd_nh("~/steering_controller");
    m_ddr.reset(new ddynamic_reconfigure::DDynamicReconfigure(dd_nh));

    m_ddr->registerVariable<double>("offset_fr", m_offset_map["fr_r"], boost::bind(&SteeringController::offsetFRCB, this, _1), "offset_fr", -0.25, 0.25);
    m_ddr->registerVariable<double>("offset_fl", m_offset_map["fl_r"], boost::bind(&SteeringController::offsetFLCB, this, _1), "offset_fl", -0.25, 0.25);
    m_ddr->registerVariable<double>("offset_bl", m_offset_map["bl_r"], boost::bind(&SteeringController::offsetBLCB, this, _1), "offset_bl", -0.25, 0.25);
    m_ddr->registerVariable<double>("offset_br", m_offset_map["br_r"], boost::bind(&SteeringController::offsetBRCB, this, _1), "offset_br", -0.25, 0.25);

    m_ddr->publishServicesTopics();
}

SteeringController::~SteeringController()
{
    m_control_loop_boolean = false;
    if (m_control_loop_thread.joinable())
        m_control_loop_thread.join();
    delete m_exact_synchronizer;
}

void SteeringController::offsetFRCB(double v)
{
    m_offset_map["fr_r"] = v;
    m_profiles[m_trajectory_map["fr_r"]]->setOffset(m_offset_map["fr_r"]);
}

void SteeringController::offsetFLCB(double v)
{
    m_offset_map["fl_r"] = v;
    m_profiles[m_trajectory_map["fl_r"]]->setOffset(m_offset_map["fl_r"]);
}

void SteeringController::offsetBLCB(double v)
{
    m_offset_map["bl_r"] = v;
    m_profiles[m_trajectory_map["bl_r"]]->setOffset(m_offset_map["bl_r"]);
}

void SteeringController::offsetBRCB(double v)
{
    m_offset_map["br_r"] = v;
    m_profiles[m_trajectory_map["br_r"]]->setOffset(m_offset_map["br_r"]);
}

void SteeringController::steeringCallback(const nexus_action_service_definition::linakP::ConstPtr &s1,
                                          const nexus_action_service_definition::linakP::ConstPtr &s2,
                                          const nexus_action_service_definition::linakP::ConstPtr &s3,
                                          const nexus_action_service_definition::linakP::ConstPtr &s4)
{
    m_fr_command = s1->pos - m_offset_map["fr_r"];
    m_fl_command = s2->pos - m_offset_map["fl_r"];
    m_bl_command = s3->pos - m_offset_map["bl_r"];
    m_br_command = s4->pos - m_offset_map["br_r"];
    m_cmd_time = ros::Time::now();
}

bool SteeringController::checklimitCommand(double &mm_command, uint8_t nodeid)
{

    if (mm_command > m_stroke_map[nodeid])
    {
        ROS_ERROR_STREAM_THROTTLE(0.5, "max stroke exceeded!");
        return false;
    }

    if (mm_command < 0)
    {
        ROS_ERROR_STREAM_THROTTLE(0.5, "less than zero!");
        return false;
    }

    return true;
}

void SteeringController::controlLoop()
{
    ros::Rate rate(m_loop_rate);
    const double rad_to_deg = 180 / M_PI;

    while (ros::ok())
    {
        if (!m_control_loop_boolean)
            return;

        if ((ros::Time::now() - m_cmd_time).toSec() > m_sec_idle)
        {
            continue;
        }

        bool av = m_profiles[m_trajectory_map["fr_r"]]->feedbackAvailable() &&
                  m_profiles[m_trajectory_map["fl_r"]]->feedbackAvailable() &&
                  m_profiles[m_trajectory_map["bl_r"]]->feedbackAvailable() &&
                  m_profiles[m_trajectory_map["br_r"]]->feedbackAvailable();

        if (!av)
        {
            ROS_WARN_THROTTLE(2, "[SteeringController::controlLoop]: Feedback not available");
            continue;
        }

        if ((!m_profiles[m_trajectory_map["fr_r"]]->isEnabled()) ||
            (!m_profiles[m_trajectory_map["fl_r"]]->isEnabled()) ||
            (!m_profiles[m_trajectory_map["bl_r"]]->isEnabled()) ||
            (!m_profiles[m_trajectory_map["br_r"]]->isEnabled()))
        {
            ROS_WARN_THROTTLE(2, "[SteeringController::controlLoop]: Profie not enabled");
        }

        if (m_disabled)
        {
            ROS_WARN_THROTTLE(2, "[SteeringController::controlLoop]: Steering Controller Disabled");
            continue;
        }

        double s1_pos = m_profiles[m_trajectory_map["fr_r"]]->getCurrentMM();
        double s2_pos = m_profiles[m_trajectory_map["fl_r"]]->getCurrentMM();
        double s3_pos = m_profiles[m_trajectory_map["bl_r"]]->getCurrentMM();
        double s4_pos = m_profiles[m_trajectory_map["br_r"]]->getCurrentMM();

        double mm_command_s1, mm_command_s2, mm_command_s3, mm_command_s4;

        m_profiles[m_trajectory_map["fr_r"]]->convertToMM(m_fr_command * rad_to_deg, mm_command_s1);
        m_profiles[m_trajectory_map["fl_r"]]->convertToMM(m_fl_command * rad_to_deg, mm_command_s2);
        m_profiles[m_trajectory_map["bl_r"]]->convertToMM(m_bl_command * rad_to_deg, mm_command_s3);
        m_profiles[m_trajectory_map["br_r"]]->convertToMM(m_br_command * rad_to_deg, mm_command_s4);

        bool c1 = checklimitCommand(mm_command_s1, m_trajectory_map["fr_r"]);
        bool c2 = checklimitCommand(mm_command_s2, m_trajectory_map["fl_r"]);
        bool c3 = checklimitCommand(mm_command_s3, m_trajectory_map["bl_r"]);
        bool c4 = checklimitCommand(mm_command_s4, m_trajectory_map["br_r"]);

        if ((!c1) || (!c2) || (!c3) || (!c4))
        {
            if (!c1)
                ROS_ERROR_STREAM_THROTTLE(0.5, "stroke limit violation for fr! " << mm_command_s1);
            if (!c2)
                ROS_ERROR_STREAM_THROTTLE(0.5, "stroke limit violation for fl! " << mm_command_s2);
            if (!c3)
                ROS_ERROR_STREAM_THROTTLE(0.5, "stroke limit violation for bl! " << mm_command_s3);
            if (!c4)
                ROS_ERROR_STREAM_THROTTLE(0.5, "stroke limit violation for br! " << mm_command_s4);
            continue;
        }
        

        std::vector<double> diffs;
        diffs.push_back(fabs(mm_command_s1 - s1_pos));
        diffs.push_back(fabs(mm_command_s2 - s2_pos));
        diffs.push_back(fabs(mm_command_s3 - s3_pos));
        diffs.push_back(fabs(mm_command_s4 - s4_pos));

        int maxElementIndex = std::max_element(diffs.begin(), diffs.end()) - diffs.begin();

        std::vector<double> percentages;
        percentages.push_back(diffs[0] / diffs[maxElementIndex]);
        percentages.push_back(diffs[1] / diffs[maxElementIndex]);
        percentages.push_back(diffs[2] / diffs[maxElementIndex]);
        percentages.push_back(diffs[3] / diffs[maxElementIndex]);

        double v_fr = round(percentages[0] * 200);
        double v_fl = round(percentages[1] * 200);
        double v_bl = round(percentages[2] * 200);
        double v_br = round(percentages[3] * 200);
        assert(v_fr <= 200);
        assert(v_fl <= 200);
        assert(v_bl <= 200);
        assert(v_br <= 200);

        m_profiles[m_trajectory_map["fr_r"]]->writeVelocity(v_fr);
        m_profiles[m_trajectory_map["fl_r"]]->writeVelocity(v_fl);
        m_profiles[m_trajectory_map["bl_r"]]->writeVelocity(v_bl);
        m_profiles[m_trajectory_map["br_r"]]->writeVelocity(v_br);

        m_profiles[m_trajectory_map["fr_r"]]->writeCommand((uint16_t)round(mm_command_s1 * 10));
        m_profiles[m_trajectory_map["fl_r"]]->writeCommand((uint16_t)round(mm_command_s2 * 10));
        m_profiles[m_trajectory_map["bl_r"]]->writeCommand((uint16_t)round(mm_command_s3 * 10));
        m_profiles[m_trajectory_map["br_r"]]->writeCommand((uint16_t)round(mm_command_s4 * 10));

        rate.sleep();
    }
}
