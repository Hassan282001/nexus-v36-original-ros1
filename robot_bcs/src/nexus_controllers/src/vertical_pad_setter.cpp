#include "vertical_pad_setter.h"

VerticalPadConfig::VerticalPadConfig(ros::NodeHandle& pnh) : pnh_(pnh) {

    pnh_.getParam("robot_name", m_robot_name);
    pnh_.param<bool>("use_delta_vertical_pad", m_use_delta_vertical_pad, true);
    pnh_.getParam("delta_frame_name", m_delta_frame_name);

    if (m_use_delta_vertical_pad)
    {
        setVerticalPadVector();
    }

    initializeVerticalPadConfigure(m_robot_name);
    setVerticalPadComponents();
    
}

void VerticalPadConfig::initializeVerticalPadConfigure(const std::string& key) {
    std::string param_name = "vertical_pad_" + key;
    pnh_.param(param_name, m_vertical_pad_info.vertical_pad, 0.0);

    //ros::NodeHandle dpnh_("/vertical_pad_" + key);
    ros::NodeHandle dpnh_(pnh_, "vertical_pad");
    ddr_ = std::make_shared<ddynamic_reconfigure::DDynamicReconfigure>(dpnh_);
    ddr_->registerVariable<double>(
        param_name, 
        m_vertical_pad_info.vertical_pad, 
        boost::bind(&VerticalPadConfig::verticalPadCallback, this, _1, key),
        "Vertical Pad " + key,
        -0.045,
        0.045
    );
    ddr_->publishServicesTopics();
}

void VerticalPadConfig::setVerticalPadVector()
{
    tf::StampedTransform transform, rotation_only;
    try
    {
        m_listener.waitForTransform("base_footprint", m_delta_frame_name,
                                    ros::Time(0), ros::Duration(30));
        m_listener.lookupTransform("base_footprint", m_delta_frame_name,
                                ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("[CodianManager]: %s", ex.what());
    }

    rotation_only.setOrigin(tf::Vector3(0, 0, 0));
    rotation_only.setBasis(transform.inverse().getBasis());

    tf::Vector3 b_point;
    b_point.setX(0);
    b_point.setY(0);
    b_point.setZ(1);

    tf::Vector3 d_point = rotation_only * b_point;

    m_vertical_pad_info.vertical_pad_vector << d_point.getX(), d_point.getY(), d_point.getZ();
    m_vertical_pad_info.vertical_pad_vector /= m_vertical_pad_info.vertical_pad_vector.norm();
}

void VerticalPadConfig::setVerticalPadComponents()
{
    if (m_use_delta_vertical_pad)
    {
        Eigen::Vector3d v = m_vertical_pad_info.vertical_pad_vector;
        v *= m_vertical_pad_info.vertical_pad;

        m_vertical_pad_info.vertical_pad_x = v(0);
        m_vertical_pad_info.vertical_pad_y = v(1);
        m_vertical_pad_info.vertical_pad_z = v(2);
    }
    else
    {
        m_vertical_pad_info.vertical_pad_x = 0;
        m_vertical_pad_info.vertical_pad_y = 0;
        m_vertical_pad_info.vertical_pad_z = m_vertical_pad_info.vertical_pad;
    }

}
void VerticalPadConfig::verticalPadCallback(double v, const std::string& key) {
    m_vertical_pad_info.vertical_pad = v;
    setVerticalPadComponents();
}

const double& VerticalPadConfig::getVerticalPadX() { return m_vertical_pad_info.vertical_pad_x; }
const double& VerticalPadConfig::getVerticalPadY() { return m_vertical_pad_info.vertical_pad_y; }
const double& VerticalPadConfig::getVerticalPadZ() { return m_vertical_pad_info.vertical_pad_z; }
