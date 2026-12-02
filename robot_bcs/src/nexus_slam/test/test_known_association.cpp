#include "slam.h"
#include "broadcaster.hpp"
#include <gtest/gtest.h>
#include "random_utility.hpp"
using namespace nexus_utility;

void setTransform(double x, double y, double z, double roll, double pitch, double yaw, const ros::Time &time, std::string from, std::string to)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(x, y, z));
    tf::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    t.setRotation(q);
    TFBroadcaster::instance()->addTransform(tf::StampedTransform(t, time, from, to));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    tf::TransformListener listener;
    double elapsed = 0.0;

    ros::Time start = ros::Time::now();
    tf::StampedTransform transform;
    while (elapsed < 5)
    {
        elapsed = ros::Time::now().toSec() - start.toSec();

        listener.waitForTransform(from, to,
                                  ros::Time(0), ros::Duration(3));
        listener.lookupTransform(from, to,
                                 ros::Time(0), transform);

        if ((transform.getOrigin().getX() == x) && (transform.getOrigin().getY() == y) && (transform.getOrigin().getZ() == z) && (transform.getBasis()[0][0] == t.getBasis()[0][0]) && (transform.getBasis()[1][0] == t.getBasis()[1][0]) && (transform.getBasis()[2][0] == t.getBasis()[2][0]) && (transform.getBasis()[0][1] == t.getBasis()[0][1]) && (transform.getBasis()[1][1] == t.getBasis()[1][1]) && (transform.getBasis()[2][1] == t.getBasis()[2][1]) && (transform.getBasis()[0][2] == t.getBasis()[0][2]) && (transform.getBasis()[1][2] == t.getBasis()[1][2]) && (transform.getBasis()[2][2] == t.getBasis()[2][2]))
        {
            break;
        }
    }

    ASSERT_EQ(transform.getOrigin().getX(), x);
    ASSERT_EQ(transform.getOrigin().getY(), y);
    ASSERT_EQ(transform.getOrigin().getZ(), z);

    ASSERT_EQ(transform.getBasis()[0][0], t.getBasis()[0][0]);
    ASSERT_EQ(transform.getBasis()[1][0], t.getBasis()[1][0]);
    ASSERT_EQ(transform.getBasis()[2][0], t.getBasis()[2][0]);
    ASSERT_EQ(transform.getBasis()[0][1], t.getBasis()[0][1]);
    ASSERT_EQ(transform.getBasis()[1][1], t.getBasis()[1][1]);
    ASSERT_EQ(transform.getBasis()[2][1], t.getBasis()[2][1]);
    ASSERT_EQ(transform.getBasis()[0][2], t.getBasis()[0][2]);
    ASSERT_EQ(transform.getBasis()[1][2], t.getBasis()[1][2]);
    ASSERT_EQ(transform.getBasis()[2][2], t.getBasis()[2][2]);
}

void updatePose(const ros::Time &time)
{
    setTransform(0, 0, 0, 0, 0, 0, time, "odom", "base_footprint");
    setTransform(0, 0, 0, 0, 0, 0, time, "map", "odom");
    setTransform(0,0,1,0,M_PI,M_PI/2,time,"base_footprint", "mid_overhead");
    setTransform(1,0,1,0,M_PI,M_PI/2,time,"base_footprint", "left_overhead");
}

std::shared_ptr<FastSLAM1> initialize(bool use_kd = false, int N = 1)
{
    ros::NodeHandle nh, pnh("~");

    std::shared_ptr<FastSLAM1> fs2 = std::make_shared<FastSLAM1>(nh, pnh, true);

    fs2->m_camera_frame = "mid_overhead_color_optical_frame";

    fs2->m_broadcast_transform = true;
    sensor_msgs::CameraInfo camera_info;

    camera_info.width = 512;
    camera_info.height = 512;
    camera_info.K[2] = 256.00001335144043;
    camera_info.K[0] = 369.71040339648243;
    camera_info.K[4] = 492.9471907558582;
    camera_info.K[5] = 192.0000046491623;

    fs2->m_camera_info_map[fs2->m_camera_frame] = camera_info;
    fs2->m_negative_information_box_visual_pub[fs2->m_camera_frame] = nh.advertise<visualization_msgs::Marker>(fs2->m_camera_frame + "_negative_information_box", 1);
    fs2->m_kd_box_visual_pub[fs2->m_camera_frame] = nh.advertise<visualization_msgs::Marker>(fs2->m_camera_frame + "_kd_box", 1);
    fs2->m_distance_map[fs2->m_camera_frame] = 1.0;
    fs2->m_negative_info_box[fs2->m_camera_frame] = std::vector<double>({0.5, 0.5, 0.5});
    fs2->m_kd_box[fs2->m_camera_frame] = std::vector<double>({0.5, 0.5, 0.5});

    fs2->m_allow_known_association_usage = true;

    fs2->m_kd_tree = use_kd;
    fs2->m_negative_information = false;
    fs2->m_rviz = false;
    fs2->m_data_association_method = "SCNN";
    if (!fs2->initialize())
        throw std::runtime_error("failed to initialize");

    return fs2;
}

nav_msgs::Odometry get_odom(double x, double y, double z, double roll, double pitch, double yaw)
{
    nav_msgs::Odometry odom;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = z;
    tf::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();

    odom.pose.covariance[0] = 0.001;
    odom.pose.covariance[7] = 0.001;
    odom.pose.covariance[14] = 0.001;
    odom.pose.covariance[21] = 0.0001;
    odom.pose.covariance[28] = 0.0001;
    odom.pose.covariance[35] = 0.0001;

    return odom;
}

nexus_msgs::objectPoint getMeasurement(double x, double y, double z, uint32_t id)
{
    nexus_msgs::objectPoint m;
    m.base.resize(3);
    m.base[0] = x;
    m.base[1] = y;
    m.base[2] = z;
    m.id = id;
    m.class_name = 2;
    return m;
}

// one measurement and it is novel
TEST(TestKnownAssociation, Test1)
{
    ros::NodeHandle nh, pnh("~");
    std::shared_ptr<FastSLAM1> fs2 = initialize();

    nav_msgs::Odometry odom = get_odom(0, 0, 0, 0, 0, 0);
    fs2->update_initialization(odom);
    fs2->update_initialization(odom);

    VectorXd zf = VectorXd::Zero(3);
    zf << 1.0, 0, 0;
    int16_t classname = 2;
    bool known_association = true;
    int id = 2;
    double u;
    double v;
    fs2->add_feature(fs2->m_particle, zf, fs2->m_Q, classname, u, v, known_association, id);
    fs2->p_first_measurement = false;

    int index = fs2->m_particle.lms().get_landmark_index_from_id(id);
    ASSERT_EQ(index, 0);
}

TEST(TestEndtoEnd, Test2)
{
    std::shared_ptr<FastSLAM1> fs2 = initialize(false);
    nav_msgs::Odometry odom = get_odom(0, 0, 0, 0, 0, 0);
    fs2->update_initialization(odom);
    fs2->update_initialization(odom);

    nexus_msgs::objectPoints msg;
    msg.header.stamp = ros::Time::now();
    msg.boxes.push_back(getMeasurement(1, 0, 0, 1));
    fs2->run(msg, odom);

    msg.header.stamp = ros::Time::now();
    fs2->run(msg, odom);

    msg.header.stamp = ros::Time::now();
    fs2->run(msg, odom);

    ASSERT_EQ(fs2->m_particle.lms().size(), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);
}

TEST(TestEndtoEnd, Test3)
{
    std::shared_ptr<FastSLAM1> fs2 = initialize(false);
    nav_msgs::Odometry odom = get_odom(0, 0, 0, 0, 0, 0);
    fs2->update_initialization(odom);
    fs2->update_initialization(odom);

    nexus_msgs::objectPoints msg;
    msg.header.stamp = ros::Time::now();
    msg.boxes.push_back(getMeasurement(1, 0, 0, 1));
    fs2->run(msg, odom);

    ASSERT_EQ(fs2->m_particle.lms().size(), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);

    msg.header.stamp = ros::Time::now();
    msg.boxes.clear();
    msg.boxes.push_back(getMeasurement(1, 0, 0, 2));
    fs2->run(msg, odom);

    ASSERT_EQ(fs2->m_particle.lms().size(), 2);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(1), 2);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(2), 1);

    msg.header.stamp = ros::Time::now();
    msg.boxes.clear();
    msg.boxes.push_back(getMeasurement(1, 0, 0, 2));
    msg.boxes.push_back(getMeasurement(1, 0, 0, 1));
    odom = get_odom(0, 0, 0, 0, 0, 0);
    fs2->run(msg, odom);

    ASSERT_EQ(fs2->m_particle.lms().size(), 2);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(1), 2);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(2), 1);
}


TEST(TestEndtoEnd, Test4)
{
    std::shared_ptr<FastSLAM1> fs2 = initialize(false);
    nav_msgs::Odometry odom = get_odom(0, 0, 0, 0, 0, 0);
    fs2->update_initialization(odom);

    nexus_msgs::objectPoints msg;
    msg.header.stamp = ros::Time::now();
    msg.boxes.push_back(getMeasurement(1, 0, 0, 1));
    fs2->run(msg, odom);

    ASSERT_EQ(fs2->m_particle.lms().size(), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);

    msg.header.stamp = ros::Time::now();
    msg.boxes.clear();
    msg.boxes.push_back(getMeasurement(0.5, 0, 0, 1));
    fs2->run(msg, odom);

    ASSERT_EQ(fs2->m_particle.lms().size(), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 0.75);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);
    
    msg.header.stamp = ros::Time::now();
    msg.boxes.clear();
    msg.boxes.push_back(getMeasurement(0.5, 0, 0, 1));
    fs2->run(msg, odom);
    
    ASSERT_EQ(fs2->m_particle.lms().size(), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);
    ASSERT_GT(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 0.5);
    ASSERT_LT(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 0.75);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);

}

TEST(TestEndtoEnd, Test5)
{
    std::shared_ptr<FastSLAM1> fs2 = initialize(false);
    nav_msgs::Odometry odom = get_odom(0, 0, 0, 0, 0, 0);
    fs2->update_initialization(odom);

    nexus_msgs::objectPoints msg;
    msg.header.stamp = ros::Time::now();
    msg.boxes.push_back(getMeasurement(1, 0, 0, 1));
    msg.boxes.push_back(getMeasurement(2, 0, 0, 2));
    fs2->run(msg, odom);

    ASSERT_EQ(fs2->m_particle.lms().size(), 2);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(0)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(0), 2);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_by_index(1)->xf()(2), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(0), 1);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(1), 0);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_id(1), 2);
    ASSERT_EQ(fs2->m_particle.lms().get_landmark_index_from_id(2), 1);

    fs2->m_particle.lms().print_list();
    
    fs2->m_Q *= 2;
    
    msg.header.stamp = ros::Time::now();
    msg.boxes.clear();
    msg.boxes.push_back(getMeasurement(0.5, 0, 0, 1));
    msg.boxes.push_back(getMeasurement(2, 0, 0, 2));
    fs2->run(msg, odom);
    
    fs2->m_particle.lms().print_list();
    
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_known_association");
    return RUN_ALL_TESTS();
}
