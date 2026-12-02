#include "slam.h"
#include <message_filters/time_synchronizer.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <sensor_msgs/Image.h>
#include <image_transport/image_transport.h>
#include <image_transport/subscriber_filter.h>

class SLAMNODE
{
public:
    SLAMNODE(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~SLAMNODE();

private:
    ros::NodeHandle &m_nh, m_pnh;
    std::string m_slam_type;
    void measurmentOdomCb(const nexus_msgs::objectPoints::ConstPtr &meas_msg, const nav_msgs::Odometry::ConstPtr &odo_msg);
    void measurmentOdomSingleImageCb(const nexus_msgs::objectPoints::ConstPtr &meas_msg, const nav_msgs::Odometry::ConstPtr &odo_msg, const sensor_msgs::ImageConstPtr &image);

    std::unique_ptr<SLAMBASE> slam_p;

    ros::Subscriber measurement_sub;
    typedef message_filters::sync_policies::ExactTime<nexus_msgs::objectPoints, nav_msgs::Odometry> m_exact_policy;
    std::unique_ptr<message_filters::Synchronizer<m_exact_policy>> m_exact_synchronizer;

    typedef message_filters::sync_policies::ExactTime<nexus_msgs::objectPoints, nav_msgs::Odometry, sensor_msgs::Image> MyExact1CamPolicy;
    std::unique_ptr<message_filters::Synchronizer<MyExact1CamPolicy>> exact_1_cam_sync_;

    message_filters::Subscriber<nexus_msgs::objectPoints> m_measurement_sub;
    message_filters::Subscriber<nav_msgs::Odometry> m_odometry_sub;

    image_transport::SubscriberFilter image_subscriber_;
    std::unique_ptr<image_transport::ImageTransport> it_;

    bool image_mode;
};

SLAMNODE::~SLAMNODE() {}

SLAMNODE::SLAMNODE(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{
    m_pnh.param<std::string>("slam_type", m_slam_type, "fastslam1");

    bool test_mode = false;
    m_pnh.param<bool>("test_mode", test_mode, false);
    slam_p = std::make_unique<FastSLAM1>(m_nh, m_pnh, test_mode);

    bool success = slam_p->initialize();
    image_mode = slam_p->m_image_mode;

    if (success)
    {
        m_measurement_sub.subscribe(m_nh, "measurement_topic", 1);
        m_odometry_sub.subscribe(m_nh, "odometry_topic", 1);

        if (image_mode)
        {
            it_.reset(new image_transport::ImageTransport(m_nh));
            image_transport::TransportHints hints("compressed", ros::TransportHints(), m_pnh);

            image_subscriber_.subscribe(*it_, "image_topic", 1, hints);

            exact_1_cam_sync_ = std::make_unique<message_filters::Synchronizer<MyExact1CamPolicy>>(MyExact1CamPolicy(5), m_measurement_sub, m_odometry_sub, image_subscriber_);
            exact_1_cam_sync_->registerCallback(boost::bind(&SLAMNODE::measurmentOdomSingleImageCb, this, _1, _2, _3));
        }
        else
        {
            m_exact_synchronizer = std::make_unique<message_filters::Synchronizer<m_exact_policy>>(m_exact_policy(5), m_measurement_sub, m_odometry_sub);
            m_exact_synchronizer->registerCallback(boost::bind(&SLAMNODE::measurmentOdomCb, this, _1, _2));
        }
    }
}

void SLAMNODE::measurmentOdomSingleImageCb(const nexus_msgs::objectPoints::ConstPtr &meas_msg, const nav_msgs::Odometry::ConstPtr &odo_msg, const sensor_msgs::ImageConstPtr &image)
{
    slam_p->set_image(*image);
    nexus_msgs::objectPoints measurements = *meas_msg;
    slam_p->run(measurements, *odo_msg);
}

void SLAMNODE::measurmentOdomCb(const nexus_msgs::objectPoints::ConstPtr &meas_msg, const nav_msgs::Odometry::ConstPtr &odo_msg)
{
    nexus_msgs::objectPoints measurements = *meas_msg;
    slam_p->run(measurements, *odo_msg);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "pf_slam_node");

    ros::NodeHandle n;
    ros::NodeHandle n_priv("~");
    srand((unsigned int)time(NULL));

    SLAMNODE slam = SLAMNODE(n, n_priv);

    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();

    return 0;
}
