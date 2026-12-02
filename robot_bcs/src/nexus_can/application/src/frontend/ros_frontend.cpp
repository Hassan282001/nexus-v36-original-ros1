#include "frontend/ros_frontend.h"

RosFrontEnd::RosFrontEnd(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{
    m_master = std::make_shared<kaco::Master>();
    m_amc_read_and_filter_as_ = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::AMCReadAndFilterAction>>(m_nh, "read_and_filter_amc", boost::bind(&RosFrontEnd::readAndFilterAMCCB, this, _1), false);
    m_control_motor_group_as_ = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::controlMotorGroupAction>>(m_nh, "initialize_motor_group", boost::bind(&RosFrontEnd::controlMotorGroupCB, this, _1), false);

    m_pnh.param<bool>("linak_out", m_run_out, true);

    if (m_run_out)
    {
        m_run_out_server = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::runOutAction>>(m_nh, "linak_out", boost::bind(&RosFrontEnd::runOutCb, this, _1), false);
    }

    m_run_in_server = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::runInAction>>(m_nh, "linak_in", boost::bind(&RosFrontEnd::runInCb, this, _1), false);
    m_run_in_all_server = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::runInAllAction>>(m_nh, "linak_all_in", boost::bind(&RosFrontEnd::runInAllCb, this, _1), false);
    m_run_out_all_server = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::runOutAllAction>>(m_nh, "linak_all_out", boost::bind(&RosFrontEnd::runOutAllCb, this, _1), false);

    m_kill_node_group_server = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::killNodeGroupAction>>(m_nh, "kill_node_group", boost::bind(&RosFrontEnd::killNodeGroupCB, this, _1), false);
    m_halt_node_group_server = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::haltNodeGroupAction>>(m_nh, "halt_node_group", boost::bind(&RosFrontEnd::haltNodeGroupCB, this, _1), false);

    m_retreive_value_server = m_nh.advertiseService("retreive_value", &RosFrontEnd::retreiveValueServiceCB, this);
    m_set_value_server = m_nh.advertiseService("set_value", &RosFrontEnd::setValueServiceCB, this);
    m_save_value_server = m_nh.advertiseService("save_value", &RosFrontEnd::saveValueServiceCB, this);
}

RosFrontEnd::~RosFrontEnd() {}

bool RosFrontEnd::saveValueServiceCB(nexus_action_service_definition::saveValue::Request &rqt, nexus_action_service_definition::saveValue::Response &resp)
{

    auto it = m_motor_map.find(rqt.controller);
    if (it == m_motor_map.end())
    {
        ROS_ERROR("%s driver is not in motor map, was not selected in launch file", rqt.controller.c_str());
        resp.res = false;
        return false;
    }

    if (m_motor_map[rqt.controller] == nullptr)
    {
        ROS_ERROR("%s driver is null in motor map", rqt.controller);
        resp.res = false;
        return false;
    }

    m_motor_map[rqt.controller]->saveObject(rqt.node_id);

    resp.res = true;
    return true;
}

bool RosFrontEnd::setValueServiceCB(nexus_action_service_definition::setValue::Request &rqt, nexus_action_service_definition::setValue::Response &resp)
{

    auto it = m_motor_map.find(rqt.controller);
    if (it == m_motor_map.end())
    {
        ROS_ERROR("%s driver is not in motor map, was not selected in launch file", rqt.controller.c_str());
        resp.res = false;
        return false;
    }

    if (m_motor_map[rqt.controller] == nullptr)
    {
        ROS_ERROR("%s driver is null in motor map", rqt.controller);
        resp.res = false;
        return false;
    }

    m_motor_map[rqt.controller]->setObject(rqt.name, rqt.node_id, rqt.val);

    resp.res = true;
    return true;
}

bool RosFrontEnd::retreiveValueServiceCB(nexus_action_service_definition::retreiveValue::Request &rqt, nexus_action_service_definition::retreiveValue::Response &resp)
{

    auto it = m_motor_map.find(rqt.controller);
    if (it == m_motor_map.end())
    {
        ROS_ERROR("%s driver is not in motor map, was not selected in launch file", rqt.controller.c_str());
        resp.res = false;
        return false;
    }

    if (m_motor_map[rqt.controller] == nullptr)
    {
        ROS_ERROR("%s driver is null in motor map", rqt.controller);
        resp.res = false;
        return false;
    }

    double val;
    m_motor_map[rqt.controller]->getObject(rqt.node_id, rqt.name, val);
    resp.res = true;
    resp.val = val;

    return true;
}

void RosFrontEnd::runInCb(const nexus_action_service_definition::runInGoalConstPtr &goal)
{
    nexus_action_service_definition::runInResult run_in_result;

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(true);
        }
    }

    if (goal->id == 5 || goal->id == 6 || goal->id == 7 || goal->id == 8)
    {
        if ((m_motor_map.find("LINAK_STEERING") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_STEERING"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKSteeringDriver>(m_motor_map["LINAK_STEERING"])->runIn(goal);
            }
        }
    }
    else if (goal->id == 9 || goal->id == 10 || goal->id == 11 || goal->id == 12)
    {
        if ((m_motor_map.find("LINAK_HEIGHT") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_HEIGHT"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKFrameDriver>(m_motor_map["LINAK_HEIGHT"])->runIn(goal);
            }
        }
    }

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(false);
        }
    }

    m_run_in_server->setSucceeded(run_in_result);
    return;
}

void RosFrontEnd::runOutCb(const nexus_action_service_definition::runOutGoalConstPtr &goal)
{
    nexus_action_service_definition::runOutResult run_out_result;

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(true);
        }
    }

    if (goal->id == 5 || goal->id == 6 || goal->id == 7 || goal->id == 8)
    {
        if ((m_motor_map.find("LINAK_STEERING") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_STEERING"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKSteeringDriver>(m_motor_map["LINAK_STEERING"])->runOut(goal);
            }
        }
    }
    else if (goal->id == 9 || goal->id == 10 || goal->id == 11 || goal->id == 12)
    {
        if ((m_motor_map.find("LINAK_HEIGHT") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_HEIGHT"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKFrameDriver>(m_motor_map["LINAK_HEIGHT"])->runOut(goal);
            }
        }
    }

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(false);
        }
    }

    m_run_out_server->setSucceeded(run_out_result);
    return;
}

void RosFrontEnd::runInAllCb(const nexus_action_service_definition::runInAllGoalConstPtr &goal)
{
    nexus_action_service_definition::runInAllResult run_in_all_result;

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(true);
        }
    }

    if (goal->steering)
    {
        if ((m_motor_map.find("LINAK_STEERING") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_STEERING"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKDriver>(m_motor_map["LINAK_STEERING"])->runInAll();
            }
        }
    }

    if (goal->frame)
    {
        if ((m_motor_map.find("LINAK_HEIGHT") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_HEIGHT"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKDriver>(m_motor_map["LINAK_HEIGHT"])->runInAll();
            }
        }
    }

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(false);
        }
    }

    m_run_in_all_server->setSucceeded(run_in_all_result);
    return;
}

void RosFrontEnd::runOutAllCb(const nexus_action_service_definition::runOutAllGoalConstPtr &goal)
{

    nexus_action_service_definition::runOutAllResult run_out_all_result;

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(true);
        }
    }

    if (goal->steering)
    {
        if ((m_motor_map.find("LINAK_STEERING") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_STEERING"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKSteeringDriver>(m_motor_map["LINAK_STEERING"])->runOutAll();
            }
        }
    }

    if (goal->frame)
    {
        if ((m_motor_map.find("LINAK_HEIGHT") != m_motor_map.end()))
        {
            if (m_motor_map["LINAK_HEIGHT"] != nullptr)
            {
                std::dynamic_pointer_cast<LINAKFrameDriver>(m_motor_map["LINAK_HEIGHT"])->runOutAll();
            }
        }
    }

    if ((m_motor_map.find("SEVCON") != m_motor_map.end()))
    {
        if (m_motor_map["SEVCON"] != nullptr)
        {
            m_motor_map["SEVCON"]->haltNodes(false);
        }
    }

    m_run_out_all_server->setSucceeded(run_out_all_result);
    return;
}

std::vector<std::shared_ptr<kaco::Device>> RosFrontEnd::get_devices(std::vector<uint8_t> ids)
{

    std::vector<std::shared_ptr<kaco::Device>> device_vec;

    if ((m_motor_map.find("AMC") != m_motor_map.end()))
    {
        if (m_motor_map["AMC"] != nullptr)
        {
            for (auto id : ids)
            {
                std::shared_ptr<kaco::Device> dev = m_motor_map["AMC"]->getDevice(id);
                if (dev != nullptr)
                    device_vec.push_back(dev);
            }

            return device_vec;
        }
    }

    return device_vec;
}

int RosFrontEnd::initialize_bus()
{

    std::string busname;
    m_pnh.param<std::string>("busname", busname, "canfast");
    // "1M", "500K", "125K", "100K", "50K", "20K", "10K" and "5K".
    m_pnh.param<std::string>("baudrate", baudrate, "500K");
    assert(baudrate == "1M" || baudrate == "500K" || baudrate == "125K" || baudrate == "100K" || baudrate == "50K" || baudrate == "20K" || baudrate == "10K" || baudrate == "5K");

    if (!m_master->start(busname, baudrate))
    {
        ROS_FATAL("starting bus failed");
        return 0;
    }
    return 1;
}

void RosFrontEnd::initialize()
{
    readParameters();

    if (!initialize_bus())
        return;

    if (m_using_amc || m_using_sevcon)
        m_sync = std::make_shared<SYNCDriver>(m_nh, m_loop_rate, m_master);

    if (m_using_amc)
    {
        m_motor_map["AMC"] = std::make_shared<AMCDriver>(m_nh, m_pnh, m_amc_id_modes, m_amc_gear_map, m_amc_polarity_map, m_amc_trajectory_maps, m_amc_homing_map, m_delta_frame_name_list, m_delta_ee_name_list, m_loop_rate, m_master, m_amc_eds_path, m_amc_delta_name_map);
        m_amc_read_and_filter_as_->start();
    }

    if (m_using_steering_linak)
    {
        m_motor_map["LINAK_STEERING"] = std::make_shared<LINAKSteeringDriver>(m_nh, m_pnh, m_linak_steering_id_modes, m_linak_steering_polarity_map, m_linak_steering_stroke_map, m_linak_trajectory_map, m_loop_rate, m_master, m_linak_eds_path);
    }

    if (m_using_height_linak)
    {
        m_motor_map["LINAK_HEIGHT"] = std::make_shared<LINAKFrameDriver>(m_nh, m_pnh, m_linak_height_id_modes, m_linak_height_polarity_map, m_linak_height_stroke_map, m_linak_frame_map, m_loop_rate, m_master, m_linak_eds_path);
    }

    if (m_using_steering_linak || m_using_height_linak)
    {
        m_run_in_server->start();
        m_run_in_all_server->start();

        if (m_run_out)
            m_run_out_server->start();
        if (m_run_out)
            m_run_out_all_server->start();
    }

    if (m_using_sevcon)
    {
        m_motor_map["SEVCON"] = std::make_shared<SEVCONDriver>(m_nh, m_pnh, m_sevcon_id_modes, m_sevcon_gear_map, m_sevcon_polarity_map, m_loop_rate, m_master, m_sevcon_eds_path);
    }

    if (m_using_amc || m_using_sevcon || m_using_height_linak || m_using_steering_linak)
        m_control_motor_group_as_->start();

    m_halt_node_group_server->start();
    m_kill_node_group_server->start();

    return;
}
