#include <ros/ros.h>
#include "nexus_delta_setter/setDeltaActivity.h"
#include "nexus_delta_setter/getDeltaActivity.h"

class DeltaSetter
{
public:
    DeltaSetter(ros::NodeHandle &nh, ros::NodeHandle &pnh)
        : m_nh(nh), m_pnh(pnh)
    {
        m_set_delta_service = m_nh.advertiseService("set_delta_activity", &DeltaSetter::setDeltaActivity, this);
    }

    bool setDeltaActivity(nexus_delta_setter::setDeltaActivity::Request &rqt, nexus_delta_setter::setDeltaActivity::Response &resp)
    {

        if (m_set)
        {
            ROS_WARN("[DeltaSetter::setDeltaActivity]: Delta activity already set");
            return false;
        }

        m_delta_left_active = rqt.delta_left;
        m_delta_mid_active = rqt.delta_mid;
        m_delta_right_active = rqt.delta_right;

        m_get_delta_service = m_nh.advertiseService("get_delta_activity", &DeltaSetter::getDeltaActivity, this);
        m_set = true;

        return true;
    }

    bool getDeltaActivity(nexus_delta_setter::getDeltaActivity::Request &rqt, nexus_delta_setter::getDeltaActivity::Response &resp)
    {
        resp.delta_left = m_delta_left_active;
        resp.delta_mid = m_delta_mid_active;
        resp.delta_right = m_delta_right_active;

        return true;
    }

private:
    bool m_delta_left_active;
    bool m_delta_mid_active;
    bool m_delta_right_active;

    ros::NodeHandle m_nh, m_pnh;
    bool m_set = false;

    ros::ServiceServer m_set_delta_service;
    ros::ServiceServer m_get_delta_service;
};

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "delta_setter_node");
    ros::NodeHandle nh, pnh("~");
    DeltaSetter n1(nh, pnh);
    ros::spin();

    return 0;
}
