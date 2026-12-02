#include "trajectory_interface.h"
#include "ros/ros.h"
#include "broadcaster.hpp"
#include "visualization_msgs/Marker.h"
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include "visualizer.hpp"
#include "collision_avoidance.h"
#include <thread>
#include <future>
#include "gtest/gtest.h"

std::shared_ptr<CollisionCheck> m_collision_checker;

template <typename R>
bool is_ready(std::future<R> const &f)
{
    return f.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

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
                                  ros::Time(0), ros::Duration(30));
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

void Prepare(std::shared_ptr<nexus_trajectory::TrajectoryInterface> &controller0,
             std::shared_ptr<nexus_trajectory::TrajectoryInterface> &controller1,
             std::shared_ptr<nexus_trajectory::TrajectoryInterface> &controller2)
{

    ros::Time::init();

    tf::Transform tleft;
    tleft.setOrigin(tf::Vector3(-0.10696562, 0.67662741, 1.16300022));
    tleft.setRotation(tf::Quaternion(0.00816514, -0.00111298, 0.70738475, 0.70678066));

    tf::Transform tmid;
    tmid.setOrigin(tf::Vector3(-0.656395122721229, -0.012088932821046172, 1.1594486610878467));
    tmid.setRotation(tf::Quaternion(0.00498663017267746, -0.006560621587956342, 0.9999659540712053, -0.00042715613670337945));

    tf::Transform tright;
    tright.setOrigin(tf::Vector3(-0.10587973311671495, -0.6997935902699488, 1.144933054601104));
    tright.setRotation(tf::Quaternion(0.0011129800032731068, 0.008165140024012462, -0.706780662078537, 0.7073847520803132));

    ros::Time time = ros::Time::now();

    double roll, pitch, yaw;
    tleft.getBasis().getRPY(roll, pitch, yaw);
    setTransform(tleft.getOrigin().getX(), tleft.getOrigin().getY(), tleft.getOrigin().getZ(), roll, pitch, yaw, time, "base_footprint", "left_delta_base_frame");

    tmid.getBasis().getRPY(roll, pitch, yaw);
    setTransform(tmid.getOrigin().getX(), tmid.getOrigin().getY(), tmid.getOrigin().getZ(), roll, pitch, yaw, time, "base_footprint", "mid_delta_base_frame");

    tright.getBasis().getRPY(roll, pitch, yaw);
    setTransform(tright.getOrigin().getX(), tright.getOrigin().getY(), tright.getOrigin().getZ(), roll, pitch, yaw, time, "base_footprint", "right_delta_base_frame");

    std::string left_delta_frame_name = "left_delta_base_frame";
    std::string mid_delta_frame_name = "mid_delta_base_frame";
    std::string right_delta_frame_name = "right_delta_base_frame";

    m_collision_checker = std::make_shared<CollisionCheck>();

    controller0->setCollisionChecker(m_collision_checker);
    controller1->setCollisionChecker(m_collision_checker);
    controller2->setCollisionChecker(m_collision_checker);

    Vec3 home_pose(0, 0, -0.6);
    uint8_t collision_index;
    m_collision_checker->registerController(home_pose, left_delta_frame_name, collision_index);
    controller0->setCollisionCheckConfig(collision_index);

    m_collision_checker->registerController(home_pose, mid_delta_frame_name, collision_index);
    controller1->setCollisionCheckConfig(collision_index);

    m_collision_checker->registerController(home_pose, right_delta_frame_name, collision_index);
    controller2->setCollisionCheckConfig(collision_index);

    std::shared_ptr<std::mutex> mtx = std::make_shared<std::mutex>();
    controller0->setCollisionMutex(mtx);
    controller1->setCollisionMutex(mtx);
    controller2->setCollisionMutex(mtx);

    controller1->setExhaustiveDebug(false);

    // i specify parameters for the cartesian path (position and velocity), here, you can have different params for each robot
    double amax = 10;
    int resolution = 10;
    nexus_trajectory::E_P2P_METHOD m = nexus_trajectory::E_P2P_METHOD::QUINTIC;
    controller0->setPointToPointConfig(0.0, resolution, m, amax, true);
    controller1->setPointToPointConfig(0.0, resolution, m, amax, true);
    controller2->setPointToPointConfig(0.0, resolution, m, amax, true);

    // here i tell it the processing order

    m_collision_checker->initialize();

    m_collision_checker->add_leg_collision_pairs(0, 1, 0, 0);
    m_collision_checker->add_leg_collision_pairs(0, 1, 1, 2);
    m_collision_checker->add_leg_collision_pairs(1, 2, 0, 0);
    m_collision_checker->add_leg_collision_pairs(1, 2, 1, 2);

    m_collision_checker->add_nogo_check(0);
    m_collision_checker->add_nogo_check(2);

    // rviz_interface rviz(n, m_collision_checker->num_robots_, m_collision_checker);
    // rviz.start();

    // ros::Duration(10).sleep();
}

void run(std::future<bool> &future0, std::future<bool> &future1, std::future<bool> &future2,
         Vec3 &start0, Vec3 &end0,
         Vec3 &start1, Vec3 &end1,
         Vec3 &start2, Vec3 &end2,
         bool midFirst = false,
         bool tryMore = false)
{

    ros::NodeHandle n;

    std::string left_delta_frame_name = "left_delta_base_frame";
    std::string mid_delta_frame_name = "mid_delta_base_frame";
    std::string right_delta_frame_name = "right_delta_base_frame";

    // i create an interface. You will want to create several for any amount of robots...
    std::shared_ptr<nexus_trajectory::TrajectoryInterface> controller0 = std::make_shared<nexus_trajectory::TrajectoryInterface>(left_delta_frame_name);
    std::shared_ptr<nexus_trajectory::TrajectoryInterface> controller1 = std::make_shared<nexus_trajectory::TrajectoryInterface>(mid_delta_frame_name);
    std::shared_ptr<nexus_trajectory::TrajectoryInterface> controller2 = std::make_shared<nexus_trajectory::TrajectoryInterface>(right_delta_frame_name);

    Prepare(controller0, controller1, controller2);

    (controller0->getCollisionCheckConfig())->setTryMore(tryMore);
    (controller1->getCollisionCheckConfig())->setTryMore(tryMore);
    (controller2->getCollisionCheckConfig())->setTryMore(tryMore);

    std::vector<TRAJECTORY_PROCESSING_ORDER> processing_order;
    processing_order = {std::make_pair("point_to_point", false), TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS, TRAJECTORY_PROCESSING_ORDER::COLLISION_CHECK};

    if (midFirst)
    {

        future1 = std::async(std::launch::async, [&controller1, start1, end1, processing_order]
                             {
                uint8_t abort_condition;
                nexus_types::Trajectory trajectory; 
                bool status = controller1->get_trajectory(trajectory, start1, end1, abort_condition, processing_order);
                return status; });
        ros::Duration(0.01).sleep();
    }

    future0 = std::async(std::launch::async, [&controller0, start0, end0, processing_order]
                         {
                uint8_t abort_condition;
                nexus_types::Trajectory trajectory; 
                bool status = controller0->get_trajectory(trajectory, start0, end0, abort_condition, processing_order);
                return status; });
    if (!midFirst)
    {
        ros::Duration(0.01).sleep();
        future1 = std::async(std::launch::async, [&controller1, start1, end1, processing_order]
                             {
                uint8_t abort_condition;
                nexus_types::Trajectory trajectory; 
                bool status = controller1->get_trajectory(trajectory, start1, end1, abort_condition, processing_order);
                return status; });
    }

    future2 = std::async(std::launch::async, [&controller2, start2, end2, processing_order]
                         {
                uint8_t abort_condition;
                nexus_types::Trajectory trajectory; 
                bool status = controller2->get_trajectory(trajectory, start2, end2, abort_condition, processing_order);
                return status; });

    while (!(is_ready<bool>(future0) && is_ready<bool>(future1) && is_ready<bool>(future2)))
    {
        ros::Duration(0.01).sleep();
    }
}

TEST(CollisionEE, all3_sametime_trajectory_random)
{
    Vec3 start = {0.0, 0.0, -0.7};
    Vec3 end = {-0.4, 0.0, -0.7};

    std::future<bool> future0, future1, future2;

    run(future0, future1, future2, start, end, start, end, start, end, false);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    if (status1)
    {
        ASSERT_EQ(m_collision_checker->causes_[0], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
        ASSERT_EQ(m_collision_checker->causes_[1], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
        ASSERT_EQ(m_collision_checker->causes_[2], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
        ASSERT_TRUE(status2 || status0);
    }
    else
    {
        ASSERT_EQ(m_collision_checker->causes_[0], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
        ASSERT_EQ(m_collision_checker->causes_[1], m_collision_checker->COLLISION_CAUSE::EE_TO_EE);
        ASSERT_EQ(m_collision_checker->causes_[2], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
        ASSERT_TRUE(status0 && status2);
    }
    ASSERT_TRUE((status0 && status2 && !status1) || (status1 && status2 && status0));
}

TEST(CollisionEE, all3_sametime_trajectory_mid_first)
{
    Vec3 start = {0.0, 0.0, -0.7};
    Vec3 end = {-0.4, 0.0, -0.7};

    std::future<bool> future0, future1, future2;

    run(future0, future1, future2, start, end, start, end, start, end, true);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    ASSERT_EQ(m_collision_checker->causes_[0], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_EQ(m_collision_checker->causes_[1], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_EQ(m_collision_checker->causes_[2], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_TRUE(status2 || status0);
}

TEST(NoCollisionEE, all3_sametime_trajectory)
{
    Vec3 start = {0.0, 0.0, -0.7};
    Vec3 end = {-0.25, 0.0, -0.7};

    std::future<bool> future0, future1, future2;

    run(future0, future1, future2, start, end, start, end, start, end);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    // std::cout << "statuses " << status1 << ", "<< status2 << ", "<< status3 << '\n';

    ASSERT_EQ(m_collision_checker->causes_[0], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_EQ(m_collision_checker->causes_[1], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_EQ(m_collision_checker->causes_[2], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);

    ASSERT_TRUE(status0 && status2 && status1);
}

TEST(CollisionEE, delta_0_1)
{
    Vec3 start0 = {0.0, 0.0, -0.7};
    Vec3 end0 = {-0.25, 0.25, -0.7};
    Vec3 start1 = {0.0, 0.0, -0.7};
    Vec3 end1 = {-0.25, -0.25, -0.7};
    Vec3 start2 = {0.0, 0.0, -0.7};
    Vec3 end2 = {-0.25, 0.0, -0.7};

    std::future<bool> future0, future1, future2;

    run(future0, future1, future2, start0, end0, start1, end1, start2, end2);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    ASSERT_EQ(m_collision_checker->causes_[2], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_TRUE(status0 != status1);
}

TEST(CollisionEE_EE, delta_0_1_midFirst)
{
    Vec3 start0 = {0.0, 0.0, -0.7};
    Vec3 end0 = {-0.25, 0.25, -0.7};
    Vec3 start1 = {0.0, 0.0, -0.7};
    Vec3 end1 = {-0.25, -0.25, -0.7};
    Vec3 start2 = {0.0, 0.0, -0.7};
    Vec3 end2 = {-0.25, 0.0, -0.7};

    std::future<bool> future0, future1, future2;

    run(future0, future1, future2, start0, end0, start1, end1, start2, end2, true);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    ASSERT_EQ(m_collision_checker->causes_[0], m_collision_checker->COLLISION_CAUSE::EE_TO_LINK);
    ASSERT_EQ(m_collision_checker->causes_[1], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_EQ(m_collision_checker->causes_[2], m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_TRUE(status1);
    ASSERT_FALSE(status0);
    ASSERT_TRUE(status2);
}

TEST(CollisionEE_link, delta_0_1)
{
    Vec3 start0 = {0.0, 0.0, -0.7};
    Vec3 end0 = {-0.2, 0.25, -0.85};
    Vec3 start1 = {0.0, 0.0, -0.7};
    Vec3 end1 = {-0.25, -0.25, -0.65};
    Vec3 start2 = {0.0, 0.0, -0.7};
    Vec3 end2 = {-0.25, 0.0, -0.7};

    std::future<bool> future0, future1, future2;

    run(future0, future1, future2, start0, end0, start1, end1, start2, end2);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    ASSERT_TRUE(status0 != status1);
}

/*
TEST(CollisionWall, delta_0_1_2) {
    Vec3 start = {0.0,0.0,-0.7};
    Vec3 end = {0.4,0.25,-0.85};

    std::future<bool> future0, future1, future2;

    run(future0, future1, future2, start, end, start, end, start, end);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    ASSERT_EQ(m_collision_checker->causes_[0],m_collision_checker->COLLISION_CAUSE::EE_TO_NOGO);
    ASSERT_EQ(m_collision_checker->causes_[1],m_collision_checker->COLLISION_CAUSE::NO_COLLISION);
    ASSERT_EQ(m_collision_checker->causes_[2],m_collision_checker->COLLISION_CAUSE::EE_TO_NOGO);

    ASSERT_FALSE(status0);
    ASSERT_TRUE(status1);
    ASSERT_FALSE(status2);
}
*/

TEST(TryMore, delta_0_1)
{
    Vec3 end = {-0.0, 0.0, -0.7};
    Vec3 start = {-0.4, 0.0, -0.7};

    std::future<bool> future0, future1, future2;

    // Without trymore
    run(future0, future1, future2, start, end, start, end, start, end);

    bool status0 = future0.get();
    bool status1 = future1.get();
    bool status2 = future2.get();

    ASSERT_TRUE(status0 && status1 && status2);

    // With trymore
    run(future0, future1, future2, start, end, start, end, start, end, false, true);

    status0 = future0.get();
    status1 = future1.get();
    status2 = future2.get();

    ASSERT_TRUE(status0);
    ASSERT_TRUE(status1);
    ASSERT_TRUE(status2);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "visualization");

    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
