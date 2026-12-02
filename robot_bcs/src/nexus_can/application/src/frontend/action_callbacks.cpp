#include "frontend/ros_frontend.h"

// Helper functions
bool initializeMotorGroup(std::shared_ptr<MotorDriver> motor_driver, const std::string &group_name, std::string &result_message, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    try
    {
        return motor_driver->initializeFromMap(group_name, technical_error_message, summary_error_message, recommended_action_message);
    }
    catch (const std::exception &e)
    {
        result_message = group_name + ": initialize action failed: " + e.what();
    }
    catch (...)
    {
        result_message = group_name + ": initialize action failed: unknown exception";
    }
    return false;
}

bool startMotorGroup(std::shared_ptr<DS402Driver> motor_driver, const std::string &group_name, std::string &result_message, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    try
    {
        return motor_driver->startNodes(result_message, technical_error_message, summary_error_message, recommended_action_message);
    }
    catch (const std::exception &e)
    {
        result_message = group_name + ": start action failed: " + e.what();
    }
    catch (...)
    {
        result_message = group_name + ": start action failed: unknown exception";
    }
    return false;
}

bool enableMotorGroup(std::shared_ptr<DS402Driver> motor_driver, const std::string &group_name, std::string &result_message, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    try
    {
        return motor_driver->enableNodes(result_message, technical_error_message, summary_error_message, recommended_action_message);
    }
    catch (const std::exception &e)
    {
        result_message = group_name + ": enable action failed: " + e.what();
    }
    catch (...)
    {
        result_message = group_name + ": enable action failed: unknown exception";
    }
    return false;
}

bool disableMotorGroup(std::shared_ptr<MotorDriver> motor_driver, const std::string &group_name, std::string &result_message, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    try
    {
        return motor_driver->disableNodes(result_message, technical_error_message, summary_error_message, recommended_action_message);
    }
    catch (const std::exception &e)
    {
        result_message = group_name + ": disable action failed: " + e.what();
    }
    catch (...)
    {
        result_message = group_name + ": disable action failed: unknown exception";
    }
    return false;
}

bool bringUpTrajectoryControllers(std::shared_ptr<MotorDriver> motor_driver, const std::string &group_name, std::string &result_message)
{
    try
    {
        return motor_driver->bringupControllers(result_message);
    }
    catch (const std::exception &e)
    {
        result_message = group_name + ": trajectory action failed: " + e.what();
    }
    catch (...)
    {
        result_message = group_name + ": trajectory action failed: unknown exception";
    }
    return false;
}

bool initializeBrakeServices(std::shared_ptr<AMCDriver> motor_driver, const std::string &group_name, std::string &result_message)
{
    try
    {
        return motor_driver->initializeBrakeServices(result_message);
    }
    catch (const std::exception &e)
    {
        result_message = group_name + ": trajectory action failed: " + e.what();
    }
    catch (...)
    {
        result_message = group_name + ": trajectory action failed: unknown exception";
    }
    return false;
}

// Main callback function
void RosFrontEnd::controlMotorGroupCB(const nexus_action_service_definition::controlMotorGroupGoalConstPtr &goal)
{
    nexus_action_service_definition::controlMotorGroupResult control_motor_group_result;
    std::string result_message;
    std::string technical_error_message;
    std::string summary_error_message;
    std::string recommended_action_message;

    if (goal->action == "initialize")
    {
        if (goal->group == "AMC")
        {
            control_motor_group_result.result = initializeMotorGroup(m_motor_map["AMC"], "AMC", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "SEVCON")
        {
            control_motor_group_result.result = initializeMotorGroup(m_motor_map["SEVCON"], "SEVCON", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "LINAK_HEIGHT")
        {
            control_motor_group_result.result = initializeMotorGroup(m_motor_map["LINAK_HEIGHT"], "LINAK_HEIGHT", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "LINAK_STEERING")
        {
            control_motor_group_result.result = initializeMotorGroup(m_motor_map["LINAK_STEERING"], "LINAK_STEERING", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else
        {
            control_motor_group_result.result = false;
            result_message = "Invalid combination of action " + goal->action + " and group " + goal->group;
        }
    }
    else if (goal->action == "start")
    {
        if (goal->group == "AMC")
        {
            control_motor_group_result.result = startMotorGroup(std::dynamic_pointer_cast<DS402Driver>(m_motor_map["AMC"]), "AMC", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "SEVCON")
        {
            control_motor_group_result.result = startMotorGroup(std::dynamic_pointer_cast<DS402Driver>(m_motor_map["SEVCON"]), "SEVCON", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else
        {
            control_motor_group_result.result = false;
            result_message = "Invalid combination of action " + goal->action + " and group " + goal->group;
        }
    }
    else if (goal->action == "enable")
    {

        if (goal->group == "AMC")
        {
            control_motor_group_result.result = enableMotorGroup(std::dynamic_pointer_cast<DS402Driver>(m_motor_map["AMC"]), "AMC", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "SEVCON")
        {
            control_motor_group_result.result = enableMotorGroup(std::dynamic_pointer_cast<DS402Driver>(m_motor_map["SEVCON"]), "SEVCON", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else
        {
            control_motor_group_result.result = false;
            result_message = "Invalid combination of action " + goal->action + " and group " + goal->group;
        }
    }
    else if (goal->action == "trajectory")
    {
        if (goal->group == "AMC")
        {
            control_motor_group_result.result = bringUpTrajectoryControllers(m_motor_map["AMC"], "AMC", result_message);
        }
        else if (goal->group == "SEVCON")
        {
            control_motor_group_result.result = bringUpTrajectoryControllers(m_motor_map["SEVCON"], "SEVCON", result_message);
        }
        else if (goal->group == "LINAK_HEIGHT")
        {
            control_motor_group_result.result = bringUpTrajectoryControllers(m_motor_map["LINAK_HEIGHT"], "LINAK_HEIGHT", result_message);
        }
        else if (goal->group == "LINAK_STEERING")
        {
            control_motor_group_result.result = bringUpTrajectoryControllers(m_motor_map["LINAK_STEERING"], "LINAK_STEERING", result_message);
        }
        else
        {
            control_motor_group_result.result = false;
            result_message = "Invalid combination of action " + goal->action + " and group " + goal->group;
        }
    }
    else if (goal->action == "brake")
    {
        if (goal->group == "AMC")
        {
            control_motor_group_result.result = initializeBrakeServices(std::dynamic_pointer_cast<AMCDriver>(m_motor_map["AMC"]), "AMC", result_message);
        }
        else
        {
            control_motor_group_result.result = false;
            result_message = "Invalid combination of action " + goal->action + " and group " + goal->group;
        }
    }
    else if (goal->action == "disable")
    {
        if (goal->group == "AMC")
        {
            control_motor_group_result.result = disableMotorGroup(m_motor_map["AMC"], "AMC", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "SEVCON")
        {
            control_motor_group_result.result = disableMotorGroup(m_motor_map["SEVCON"], "SEVCON", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "LINAK_HEIGHT")
        {
            control_motor_group_result.result = disableMotorGroup(m_motor_map["LINAK_HEIGHT"], "LINAK_HEIGHT", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else if (goal->group == "LINAK_STEERING")
        {
            control_motor_group_result.result = disableMotorGroup(m_motor_map["LINAK_STEERING"], "LINAK_STEERING", result_message, technical_error_message, summary_error_message, recommended_action_message);
        }
        else
        {
            control_motor_group_result.result = false;
            result_message = "Invalid combination of action " + goal->action + " and group " + goal->group;
        }
    }
    else
    {
        control_motor_group_result.result = false;
        result_message = "Invalid action " + goal->action;
    }

    if (control_motor_group_result.result)
    {
        ROS_INFO_STREAM("[RosFrontEnd::controlMotorGroupCB]: " << goal->group << " : " << goal->action << " : "
                                                               << "succeeded");
        m_control_motor_group_as_->setSucceeded(control_motor_group_result, result_message);
    }
    else
    {
        ROS_ERROR_STREAM("[RosFrontEnd::controlMotorGroupCB]: " << goal->group << " : " << goal->action << " : "
                                                                << "failed");

        control_motor_group_result.error_report.technical_error.data = technical_error_message;
        control_motor_group_result.error_report.summary_error.data = summary_error_message;
        control_motor_group_result.error_report.recommended_action.data = recommended_action_message;
    
        m_control_motor_group_as_->setAborted(control_motor_group_result, result_message);
    }
}

void RosFrontEnd::readAndFilterAMCCB(const nexus_action_service_definition::AMCReadAndFilterGoalConstPtr &goal)
{
    nexus_action_service_definition::AMCReadAndFilterResult amc_read_and_filter_result;

    if (m_motor_map["AMC"] == nullptr)
    {
        amc_read_and_filter_result.result = false;
        m_amc_read_and_filter_as_->setAborted(amc_read_and_filter_result, std::string("amc driver is nullptr, was not selected in launch file"));
        return;
    }

    std::string error_description = "";
    bool delta_left;
    bool delta_mid;
    bool delta_right;

    if (!std::dynamic_pointer_cast<AMCDriver>(m_motor_map["AMC"])->readAndFilter(error_description, delta_left, delta_mid, delta_right))
    {
        amc_read_and_filter_result.result = false;
        m_amc_read_and_filter_as_->setAborted(amc_read_and_filter_result, std::string(error_description));
        return;
    }

    amc_read_and_filter_result.delta_left = delta_left;
    amc_read_and_filter_result.delta_mid = delta_mid;
    amc_read_and_filter_result.delta_right = delta_right;

    amc_read_and_filter_result.result = true;
    m_amc_read_and_filter_as_->setSucceeded(amc_read_and_filter_result, std::string(error_description));
    return;
}

void RosFrontEnd::haltNode(std::shared_ptr<MotorDriver> &md, uint32_t nodeId, bool halt)
{
    md->haltNode(nodeId, halt);
}

void RosFrontEnd::killNodeGroupCB(const nexus_action_service_definition::killNodeGroupGoalConstPtr &goal)
{
    ROS_WARN_STREAM("Halting and Killing Node Group " << goal->node_group.c_str());

    nexus_action_service_definition::killNodeGroupResult kill_node_group_result;

    CONTROLLER_TYPE node_group_type;
    if (goal->node_group == "AMC")
        node_group_type = CONTROLLER_TYPE::AMC;
    else if (goal->node_group == "LINAK_STEERING")
        node_group_type = CONTROLLER_TYPE::LINAK_STEERING;
    else if (goal->node_group == "LINAK_HEIGHT")
        node_group_type = CONTROLLER_TYPE::LINAK_HEIGHT;
    else if (goal->node_group == "SEVCON")
        node_group_type = CONTROLLER_TYPE::SEVCON;

    if (m_motor_map[goal->node_group] == nullptr)
    {
        ROS_ERROR("%s driver is nullptr, was not selected in launch file", goal->node_group.c_str());
        kill_node_group_result.result = false;
        m_kill_node_group_server->setAborted(kill_node_group_result, goal->node_group + " driver is nullptr, was not selected in launch file");
        return;
    }

    try
    {

        for (const auto &it : m_controller_map)
        {
            if (it.second == node_group_type)
            {
                haltNode(m_motor_map[goal->node_group], it.first, true);
            }
        }

        for (const auto &it : m_controller_map)
        {
            if (it.second == node_group_type)
            {
                bool halted = false;
                while (!m_kill_node_group_server->isPreemptRequested())
                {

                    halted = m_motor_map[goal->node_group]->isTrajectoryStop(it.first);
                    if (halted)
                        break;

                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }

                if (!halted)
                {
                    ROS_ERROR_STREAM("[RosFrontEnd::killNodeGroupCB]: " << goal->node_group << ": Failed to Halt");
                    kill_node_group_result.result = false;
                    m_kill_node_group_server->setAborted(kill_node_group_result, goal->node_group + " failed to halt node in time");
                    return;
                }
            }
        }

        for (const auto &it : m_controller_map)
        {
            if (it.second == node_group_type)
            {
                m_motor_map[goal->node_group]->killNode(it.first);
            }
        }

        for (const auto &it : m_controller_map)
        {
            if (it.second == node_group_type)
            {
                bool has_id = true;
                while (!m_kill_node_group_server->isPreemptRequested())
                {
                    has_id = m_motor_map[goal->node_group]->checkHasID(it.first);
                    if (!has_id)
                        break;
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }

                if (has_id)
                {
                    ROS_ERROR_STREAM("[RosFrontEnd::killNodeGroupCB]: " << goal->node_group << ": Failed to Kill");
                    kill_node_group_result.result = false;
                    m_kill_node_group_server->setAborted(kill_node_group_result, goal->node_group + " failed to kill node in time");
                    return;
                }
            }
        }
    }
    catch (...)
    {
        ROS_ERROR("Exception halting and killing nodes for %s driver", goal->node_group.c_str());
        kill_node_group_result.result = false;
        m_kill_node_group_server->setAborted(kill_node_group_result, goal->node_group + " driver is nullptr, was not selected in launch file");
        return;
    }

    ROS_INFO_STREAM("[RosFrontEnd::killNodeGroupCB]: Killed Group " + goal->node_group);
    kill_node_group_result.result = true;
    m_kill_node_group_server->setSucceeded(kill_node_group_result, "Killed Group " + goal->node_group);
    return;
}

void RosFrontEnd::haltNodeGroupCB(const nexus_action_service_definition::haltNodeGroupGoalConstPtr &goal)
{
    ROS_WARN_STREAM("Halting Node Group " << goal->node_group.c_str());

    nexus_action_service_definition::haltNodeGroupResult halt_node_group_result;

    CONTROLLER_TYPE node_group_type;
    if (goal->node_group == "AMC")
        node_group_type = CONTROLLER_TYPE::AMC;
    else if (goal->node_group == "LINAK_STEERING")
        node_group_type = CONTROLLER_TYPE::LINAK_STEERING;
    else if (goal->node_group == "LINAK_HEIGHT")
        node_group_type = CONTROLLER_TYPE::LINAK_HEIGHT;
    else if (goal->node_group == "SEVCON")
        node_group_type = CONTROLLER_TYPE::SEVCON;

    if (m_motor_map[goal->node_group] == nullptr)
    {
        ROS_ERROR("%s driver is nullptr, was not selected in launch file", goal->node_group.c_str());
        halt_node_group_result.result = false;
        m_halt_node_group_server->setAborted(halt_node_group_result, goal->node_group + " driver is nullptr, was not selected in launch file");
        return;
    }

    for (const auto &it : m_controller_map)
    {
        if (it.second == node_group_type)
        {
            haltNode(m_motor_map[goal->node_group], it.first, goal->halt);
        }
    }

    for (const auto &it : m_controller_map)
    {
        if (it.second == node_group_type)
        {
            bool halted = false;
            while (!(m_halt_node_group_server->isPreemptRequested()) && goal->halt)
            {
                halted = m_motor_map[goal->node_group]->isTrajectoryStop(it.first);
                if (halted)
                    break;
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }

            if (!halted && goal->halt)
            {
                ROS_ERROR_STREAM("[RosFrontEnd::haltNodeGroupCB]: " << goal->node_group << ": Failed to Halt");
                halt_node_group_result.result = false;
                m_halt_node_group_server->setAborted(halt_node_group_result, std::string("failed to halt node in time"));
                return;
            }
        }
    }

    ROS_INFO_STREAM("[RosFrontEnd::haltNodeGroupCB]: Halted Group " + goal->node_group);
    halt_node_group_result.result = true;
    m_halt_node_group_server->setSucceeded(halt_node_group_result, "Halted Group " + goal->node_group);
    return;
}
