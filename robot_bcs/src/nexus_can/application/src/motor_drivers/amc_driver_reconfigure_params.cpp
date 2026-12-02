#include "motor_drivers/motor_driver.h"

void AMCDriver::initializeReconfigure()
{
    m_pnh.param<double>("read_encoder_frequency", m_read_encoder_frequency, 0.05);

    m_pnh.param<bool>("read_encoder_health", m_node_1_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_2_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_3_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_4_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_5_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_6_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_7_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_8_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_9_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_10_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_11_read_encoder_health, false);
    m_pnh.param<bool>("read_encoder_health", m_node_12_read_encoder_health, false);

    m_pnh.param<bool>("read_sin_cos_levels", m_node_1_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_2_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_3_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_4_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_5_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_6_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_7_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_8_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_9_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_10_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_11_read_sin_cos_levels, false);
    m_pnh.param<bool>("read_sin_cos_levels", m_node_12_read_sin_cos_levels, false);

    readEncoderFrequency(m_read_encoder_frequency);

    ros::NodeHandle dd_nh("~/amc_driver");
    m_ddr.reset(new ddynamic_reconfigure::DDynamicReconfigure(dd_nh));
    setupDdreconfigureParams();
}

void AMCDriver::setupDdreconfigureParams()
{
    m_ddr->registerVariable<double>("read_encoder_frequency", m_read_encoder_frequency, boost::bind(&AMCDriver::readEncoderFrequency, this, _1), "read_encoder_frequency", 0.5, 5);
    m_ddr->registerVariable<bool>("node_1_read_encoder_health", m_node_1_read_encoder_health, boost::bind(&AMCDriver::node1ReadEncoderHealth, this, _1), "node_1_read_encoder_health");
    m_ddr->registerVariable<bool>("node_2_read_encoder_health", m_node_2_read_encoder_health, boost::bind(&AMCDriver::node2ReadEncoderHealth, this, _1), "node_2_read_encoder_health");
    m_ddr->registerVariable<bool>("node_3_read_encoder_health", m_node_3_read_encoder_health, boost::bind(&AMCDriver::node3ReadEncoderHealth, this, _1), "node_3_read_encoder_health");
    m_ddr->registerVariable<bool>("node_4_read_encoder_health", m_node_4_read_encoder_health, boost::bind(&AMCDriver::node4ReadEncoderHealth, this, _1), "node_4_read_encoder_health");
    m_ddr->registerVariable<bool>("node_5_read_encoder_health", m_node_5_read_encoder_health, boost::bind(&AMCDriver::node5ReadEncoderHealth, this, _1), "node_5_read_encoder_health");
    m_ddr->registerVariable<bool>("node_6_read_encoder_health", m_node_6_read_encoder_health, boost::bind(&AMCDriver::node6ReadEncoderHealth, this, _1), "node_6_read_encoder_health");
    m_ddr->registerVariable<bool>("node_7_read_encoder_health", m_node_7_read_encoder_health, boost::bind(&AMCDriver::node7ReadEncoderHealth, this, _1), "node_7_read_encoder_health");
    m_ddr->registerVariable<bool>("node_8_read_encoder_health", m_node_8_read_encoder_health, boost::bind(&AMCDriver::node8ReadEncoderHealth, this, _1), "node_8_read_encoder_health");
    m_ddr->registerVariable<bool>("node_9_read_encoder_health", m_node_9_read_encoder_health, boost::bind(&AMCDriver::node9ReadEncoderHealth, this, _1), "node_9_read_encoder_health");
    m_ddr->registerVariable<bool>("node_10_read_encoder_health", m_node_10_read_encoder_health, boost::bind(&AMCDriver::node10ReadEncoderHealth, this, _1), "node_10_read_encoder_health");
    m_ddr->registerVariable<bool>("node_11_read_encoder_health", m_node_11_read_encoder_health, boost::bind(&AMCDriver::node11ReadEncoderHealth, this, _1), "node_11_read_encoder_health");
    m_ddr->registerVariable<bool>("node_12_read_encoder_health", m_node_12_read_encoder_health, boost::bind(&AMCDriver::node12ReadEncoderHealth, this, _1), "node_12_read_encoder_health");

    m_ddr->registerVariable<bool>("node_1_read_sin_cos_levels", m_node_1_read_sin_cos_levels, boost::bind(&AMCDriver::node1ReadSinCosLevel, this, _1), "node_1_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_2_read_sin_cos_levels", m_node_2_read_sin_cos_levels, boost::bind(&AMCDriver::node2ReadSinCosLevel, this, _1), "node_2_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_3_read_sin_cos_levels", m_node_3_read_sin_cos_levels, boost::bind(&AMCDriver::node3ReadSinCosLevel, this, _1), "node_3_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_4_read_sin_cos_levels", m_node_4_read_sin_cos_levels, boost::bind(&AMCDriver::node4ReadSinCosLevel, this, _1), "node_4_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_5_read_sin_cos_levels", m_node_5_read_sin_cos_levels, boost::bind(&AMCDriver::node5ReadSinCosLevel, this, _1), "node_5_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_6_read_sin_cos_levels", m_node_6_read_sin_cos_levels, boost::bind(&AMCDriver::node6ReadSinCosLevel, this, _1), "node_6_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_7_read_sin_cos_levels", m_node_7_read_sin_cos_levels, boost::bind(&AMCDriver::node7ReadSinCosLevel, this, _1), "node_7_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_8_read_sin_cos_levels", m_node_8_read_sin_cos_levels, boost::bind(&AMCDriver::node8ReadSinCosLevel, this, _1), "node_8_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_9_read_sin_cos_levels", m_node_9_read_sin_cos_levels, boost::bind(&AMCDriver::node9ReadSinCosLevel, this, _1), "node_9_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_10_read_sin_cos_levels", m_node_10_read_sin_cos_levels, boost::bind(&AMCDriver::node10ReadSinCosLevel, this, _1), "node_10_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_11_read_sin_cos_levels", m_node_11_read_sin_cos_levels, boost::bind(&AMCDriver::node11ReadSinCosLevel, this, _1), "node_11_read_sin_cos_levels");
    m_ddr->registerVariable<bool>("node_12_read_sin_cos_levels", m_node_12_read_sin_cos_levels, boost::bind(&AMCDriver::node12ReadSinCosLevel, this, _1), "node_12_read_sin_cos_levels");

    m_ddr->publishServicesTopics();
}

void AMCDriver::readEncoderFrequency(double value)
{
    m_read_encoder_frequency = value;

    toggleEncoderHealthThread(m_node_1_read_encoder_health, 1);
    toggleEncoderHealthThread(m_node_2_read_encoder_health, 2);
    toggleEncoderHealthThread(m_node_3_read_encoder_health, 3);
    toggleEncoderHealthThread(m_node_4_read_encoder_health, 4);
    toggleEncoderHealthThread(m_node_5_read_encoder_health, 5);
    toggleEncoderHealthThread(m_node_6_read_encoder_health, 6);
    toggleEncoderHealthThread(m_node_7_read_encoder_health, 7);
    toggleEncoderHealthThread(m_node_8_read_encoder_health, 8);
    toggleEncoderHealthThread(m_node_9_read_encoder_health, 9);
    toggleEncoderHealthThread(m_node_10_read_encoder_health, 10);
    toggleEncoderHealthThread(m_node_11_read_encoder_health, 11);
    toggleEncoderHealthThread(m_node_12_read_encoder_health, 12);

    toggleEncoderSinCosThread(m_node_1_read_sin_cos_levels, 1);
    toggleEncoderSinCosThread(m_node_2_read_sin_cos_levels, 2);
    toggleEncoderSinCosThread(m_node_3_read_sin_cos_levels, 3);
    toggleEncoderSinCosThread(m_node_4_read_sin_cos_levels, 4);
    toggleEncoderSinCosThread(m_node_5_read_sin_cos_levels, 5);
    toggleEncoderSinCosThread(m_node_6_read_sin_cos_levels, 6);
    toggleEncoderSinCosThread(m_node_7_read_sin_cos_levels, 7);
    toggleEncoderSinCosThread(m_node_8_read_sin_cos_levels, 8);
    toggleEncoderSinCosThread(m_node_9_read_sin_cos_levels, 9);
    toggleEncoderSinCosThread(m_node_10_read_sin_cos_levels, 10);
    toggleEncoderSinCosThread(m_node_11_read_sin_cos_levels, 11);
    toggleEncoderSinCosThread(m_node_12_read_sin_cos_levels, 12);
}

void AMCDriver::toggleEncoderHealthThread(bool value, uint8_t node_id)
{

    if (!checkHasID(node_id))
    {
        ROS_WARN_STREAM("Non Existent Node " << (unsigned)node_id);
        return;
    }

    std::shared_ptr<AMCNode> amc_node = std::dynamic_pointer_cast<AMCNode>(m_nodes[node_id]);

    if (value)
    {
        if (amc_node->m_encoder_health_value_thread.joinable())
        {
            amc_node->m_encoder_health_value_thread_boolean = false;
            amc_node->m_thread_cond.notify_all();
            amc_node->m_encoder_health_value_thread.join();
        }

        amc_node->m_encoder_health_value_thread_boolean = true;
        amc_node->m_encoder_health_value_thread = std::thread(&AMCNode::encoderHealthThread, &(*amc_node), m_read_encoder_frequency);
    }
    else
    {
        if (amc_node->m_encoder_health_value_thread.joinable())
        {

            amc_node->m_encoder_health_value_thread_boolean = false;
            amc_node->m_thread_cond.notify_all();
            amc_node->m_encoder_health_value_thread.join();
        }
    }
}

void AMCDriver::toggleEncoderSinCosThread(bool value, uint8_t node_id)
{

    if (!checkHasID(node_id))
    {
        ROS_WARN_STREAM("Non Existent Node " << (unsigned)node_id);
        return;
    }

    std::shared_ptr<AMCNode> amc_node = std::dynamic_pointer_cast<AMCNode>(m_nodes[node_id]);

    if (value)
    {

        if (amc_node->m_encoder_sin_cos_value_thread.joinable())
        {
            amc_node->m_encoder_sin_cos_value_thread_boolean = false;
            amc_node->m_sin_cos_thread_cond.notify_all();
            amc_node->m_encoder_sin_cos_value_thread.join();
        }

        amc_node->m_encoder_sin_cos_value_thread_boolean = true;
        amc_node->m_encoder_sin_cos_value_thread = std::thread(&AMCNode::encoderSinCosThread, &(*amc_node), m_read_encoder_frequency);
    }
    else
    {
        if (amc_node->m_encoder_sin_cos_value_thread.joinable())
        {

            amc_node->m_encoder_sin_cos_value_thread_boolean = false;
            amc_node->m_sin_cos_thread_cond.notify_all();
            amc_node->m_encoder_sin_cos_value_thread.join();
        }
    }
}

void AMCDriver::node1ReadEncoderHealth(bool value)
{
    m_node_1_read_encoder_health = value;
    toggleEncoderHealthThread(value, 1);
}

void AMCDriver::node2ReadEncoderHealth(bool value)
{
    m_node_2_read_encoder_health = value;
    toggleEncoderHealthThread(value, 2);
}

void AMCDriver::node3ReadEncoderHealth(bool value)
{
    m_node_3_read_encoder_health = value;
    toggleEncoderHealthThread(value, 3);
}

void AMCDriver::node4ReadEncoderHealth(bool value)
{
    m_node_4_read_encoder_health = value;
    toggleEncoderHealthThread(value, 4);
}

void AMCDriver::node5ReadEncoderHealth(bool value)
{
    m_node_5_read_encoder_health = value;
    toggleEncoderHealthThread(value, 5);
}

void AMCDriver::node6ReadEncoderHealth(bool value)
{
    m_node_6_read_encoder_health = value;
    toggleEncoderHealthThread(value, 6);
}

void AMCDriver::node7ReadEncoderHealth(bool value)
{
    m_node_7_read_encoder_health = value;
    toggleEncoderHealthThread(value, 7);
}

void AMCDriver::node8ReadEncoderHealth(bool value)
{
    m_node_8_read_encoder_health = value;
    toggleEncoderHealthThread(value, 8);
}

void AMCDriver::node9ReadEncoderHealth(bool value)
{
    m_node_9_read_encoder_health = value;
    toggleEncoderHealthThread(value, 9);
}

void AMCDriver::node10ReadEncoderHealth(bool value)
{
    m_node_10_read_encoder_health = value;
    toggleEncoderHealthThread(value, 10);
}

void AMCDriver::node11ReadEncoderHealth(bool value)
{
    m_node_11_read_encoder_health = value;
    toggleEncoderHealthThread(value, 11);
}

void AMCDriver::node12ReadEncoderHealth(bool value)
{
    m_node_12_read_encoder_health = value;
    toggleEncoderHealthThread(value, 12);
}

void AMCDriver::node1ReadSinCosLevel(bool value)
{
    m_node_1_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 1);
}

void AMCDriver::node2ReadSinCosLevel(bool value)
{
    m_node_2_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 2);
}

void AMCDriver::node3ReadSinCosLevel(bool value)
{
    m_node_3_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 3);
}

void AMCDriver::node4ReadSinCosLevel(bool value)
{
    m_node_4_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 4);
}

void AMCDriver::node5ReadSinCosLevel(bool value)
{
    m_node_5_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 5);
}

void AMCDriver::node6ReadSinCosLevel(bool value)
{
    m_node_6_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 6);
}

void AMCDriver::node7ReadSinCosLevel(bool value)
{
    m_node_7_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 7);
}

void AMCDriver::node8ReadSinCosLevel(bool value)
{
    m_node_8_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 8);
}

void AMCDriver::node9ReadSinCosLevel(bool value)
{
    m_node_9_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 9);
}

void AMCDriver::node10ReadSinCosLevel(bool value)
{
    m_node_10_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 10);
}

void AMCDriver::node11ReadSinCosLevel(bool value)
{
    m_node_11_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 11);
}

void AMCDriver::node12ReadSinCosLevel(bool value)
{
    m_node_12_read_sin_cos_levels = value;
    toggleEncoderSinCosThread(value, 12);
}
