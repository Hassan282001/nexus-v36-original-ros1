#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <sensor_msgs/Imu.h>

class ImuSync
{
public:
    ImuSync(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~ImuSync();

private:
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Imu, sensor_msgs::Imu> m_approximate_policy;
    message_filters::Synchronizer<m_approximate_policy> *m_approximate_synchronizer;

    void callback(const sensor_msgs::Imu::ConstPtr &, const sensor_msgs::Imu::ConstPtr &);
    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;
    message_filters::Subscriber<sensor_msgs::Imu> gyro_sub_;
    message_filters::Subscriber<sensor_msgs::Imu> accel_sub_;
    ros::Publisher imu_pub_;
};

ImuSync::ImuSync(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{
    imu_pub_ = m_nh.advertise<sensor_msgs::Imu>("imu/data_raw", 1);
    gyro_sub_.subscribe(m_nh, "mid_overhead/gyro/sample", 1);
    accel_sub_.subscribe(m_nh, "mid_overhead/accel/sample", 1);

    m_approximate_synchronizer = new message_filters::Synchronizer<m_approximate_policy>(m_approximate_policy(25), gyro_sub_, accel_sub_);
    m_approximate_synchronizer->registerCallback(boost::bind(&ImuSync::callback, this, _1, _2));
}

ImuSync::~ImuSync() {}

void ImuSync::callback(const sensor_msgs::Imu::ConstPtr &gyro, const sensor_msgs::Imu::ConstPtr &accel)
{
    sensor_msgs::Imu out_msg;
    out_msg.header.stamp.fromSec((gyro->header.stamp.toSec() + accel->header.stamp.toSec()) / 2.0);
    // out_msg.header.frame_id = gyro->header.frame_id;
    out_msg.header.frame_id = "imu";

    out_msg.angular_velocity = gyro->angular_velocity;
    out_msg.angular_velocity_covariance = gyro->angular_velocity_covariance;

    out_msg.linear_acceleration = accel->linear_acceleration;
    out_msg.linear_acceleration_covariance = accel->linear_acceleration_covariance;

    imu_pub_.publish(out_msg);
}

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "imu_sync");
    ros::NodeHandle nh, pnh("~");
    ImuSync imusync(nh, pnh);
    ros::spin();
}