#include "ros/ros.h"
#include "visualization_msgs/Marker.h"
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include "trajectory_interface.h"
#include "collision_avoidance.h"

// #include <std_srvs/Empty.h>
#include <thread>
// #include <mutex>
#include <stdlib.h>

#include <sstream>

nexus_types::Trajectory circle_traj(ros::Time start_time, ros::Time end_time, int resolution = 1000, double r = 0.285, double z = -0.584466)
{
    nexus_types::Trajectory traj;
    TD4_Codian robot = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>());
    double xc = 0.075, yc = 0, x, y;
    double end = end_time.toSec();
    double start = start_time.toSec();
    double step = (2 * M_PI) / resolution;
    double time_step = (end_t - start_t) / resolution;

    double time = 0.0;
    Vec3 joint;
    for (double i = 0; i < 2 * M_PI; i = i + step)
    {
        x = r * cos(i);
        y = r * sin(i);
        z = 0.3 * h_ws * (sin(5 * i) - 1.0) - Z_tw;
        time += time_step;
        int stat = robot.inverse_kinematics(Vec3(x, y, z), joint);
        if (stat == 0)
            continue;
        traj.c_positions.push_back(Vec3(x, y, z));
        traj.j_positions.push_back(joint);
        traj.times.push_back(time);
        traj.start_time = start_time;
    }

    return traj;
}

void static_transform_publisher(std::string id)
{
    static tf2_ros::StaticTransformBroadcaster static_broadcaster;
    geometry_msgs::TransformStamped static_transformStamped;
    static_transformStamped.header.stamp = ros::Time::now();
    static_transformStamped.header.frame_id = "map";
    static_transformStamped.child_frame_id = id;
    static_transformStamped.transform.translation.x = 0;
    static_transformStamped.transform.translation.y = 0;
    static_transformStamped.transform.translation.z = 0;
    tf2::Quaternion quat;
    quat.setRPY(0, 0, 0);
    static_transformStamped.transform.rotation.x = quat.x();
    static_transformStamped.transform.rotation.y = quat.y();
    static_transformStamped.transform.rotation.z = quat.z();
    static_transformStamped.transform.rotation.w = quat.w();
    static_broadcaster.sendTransform(static_transformStamped);
}

visualization_msgs::Marker marker_cylinder_create(double color, int robot_index)
{
    visualization_msgs::Marker marker;
    std::string id = "delta_EE" + std::to_string(robot_index);
    marker.header.frame_id = id;
    marker.header.stamp = ros::Time();
    marker.ns = "ee";
    marker.id = robot_index;
    marker.type = visualization_msgs::Marker::CYLINDER;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position.x = real_bases[robot_index](0, 3);
    marker.pose.position.y = real_bases[robot_index](1, 3);
    marker.pose.position.z = real_bases[robot_index](2, 3);
    Eigen::Quaterniond quat(real_bases[robot_index].topLeftCorner<3, 3>());
    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.70711;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 0.70711;
    marker.scale.x = safe_dist_EE;
    marker.scale.y = safe_dist_EE;
    marker.scale.z = EE_size;
    marker.color.a = 1.0; // Don't forget to set the alpha!
    marker.color.r = color;
    marker.color.g = color - 0.5;
    marker.color.b = 0.5 - color;

    static_transform_publisher(id);

    return marker;
}

visualization_msgs::Marker marker_line_create(double color, int robot_index)
{
    visualization_msgs::Marker marker;
    std::string id = "delta_link" + std::to_string(robot_index);
    marker.header.frame_id = id;
    marker.header.stamp = ros::Time();
    marker.ns = "links";
    marker.id = robot_index;
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position.x = real_bases[robot_index](0, 3);
    marker.pose.position.y = real_bases[robot_index](1, 3);
    marker.pose.position.z = real_bases[robot_index](2, 3);
    Eigen::Quaterniond quat(real_bases[robot_index].topLeftCorner<3, 3>());
    marker.pose.orientation.x = quat.x();
    marker.pose.orientation.y = quat.y();
    marker.pose.orientation.z = quat.z();
    marker.pose.orientation.w = quat.w();
    marker.scale.x = safe_dist_link / 4.0;
    marker.color.a = 1.0; // Don't forget to set the alpha!
    marker.color.r = color;
    marker.color.g = color - 0.5;
    marker.color.b = 0.5 - color;

    static_transform_publisher(id);

    return marker;
}

void marker_update(visualization_msgs::Marker &marker, std::vector<Vec3> elbow, std::vector<Vec3> wrist, std::vector<Vec3> shoulder)
{
    geometry_msgs::Point p;
    marker.points.clear();
    marker.header.stamp = ros::Time::now();
    for (int i = 0; i < 3; i++)
    {
        p.x = shoulder[i][0];
        p.y = shoulder[i][1];
        p.z = shoulder[i][2];

        marker.points.push_back(p);
        p.x = elbow[i][0];
        p.y = elbow[i][1];
        p.z = elbow[i][2];
        marker.points.push_back(p);
        p.x = elbow[i][0];
        if (i == 1 || i == 2)
            p.x += bundle / 2;
        p.y = elbow[i][1];
        if (i == 0)
            p.y += bundle / 2;
        p.z = elbow[i][2];
        marker.points.push_back(p);

        p.x = wrist[i][0];
        if (i == 1 || i == 2)
            p.x += bundle / 2;
        p.y = wrist[i][1];
        if (i == 0)
            p.y += bundle / 2;
        p.z = wrist[i][2];
        marker.points.push_back(p);
        p.x = elbow[i][0];
        if (i == 1 || i == 2)
            p.x -= bundle / 2;
        p.y = elbow[i][1];
        if (i == 0)
            p.y -= bundle / 2;
        p.z = elbow[i][2];
        marker.points.push_back(p);
        p.x = wrist[i][0];
        if (i == 1 || i == 2)
            p.x -= bundle / 2;
        p.y = wrist[i][1];
        if (i == 0)
            p.y -= bundle / 2;
        p.z = wrist[i][2];
        marker.points.push_back(p);
        marker.points.push_back(marker.points[2 + i * 10]);
        marker.points.push_back(marker.points[4 + i * 10]);
        marker.points.push_back(marker.points[3 + i * 10]);
        marker.points.push_back(marker.points[5 + i * 10]);
    }
}

void marker_update(visualization_msgs::Marker &marker, int robot_index, const Vec3 &point)
{
    // geometry_msgs::Point p;
    // marker.points.clear();
    marker.header.stamp = ros::Time::now();
    Eigen::Matrix4d pt;
    pt << 1.0, 0.0, 0.0, point[0],
        0.0, 1.0, 0.0, point[1],
        0.0, 0.0, 1.0, point[2],
        0.0, 0.0, 0.0, 1.0;
    pt = real_bases[robot_index] * pt;
    marker.pose.position.x = pt(0, 3);
    marker.pose.position.y = pt(1, 3);
    marker.pose.position.z = pt(2, 3) - EE_size / 4.0;
    if (robot_index == 1)
        marker.pose.position.x -= EE_size / 4.0;
    if (robot_index == 0)
        marker.pose.position.x -= EE_size / 4.0;
    if (robot_index == 2)
        marker.pose.position.x -= EE_size / 4.0;
    /*p.x = point.x;
    p.y = point.y;
    p.z = point.z;
    marker.points.push_back(p);
    p.x = point.x;
    p.y = point.y;
    p.z = point.z;
    if (robot_index==1) p.x -= EE_size/3.0;
    if (robot_index==0) p.y -= EE_size/3.0;
    if (robot_index==2) p.y += EE_size/3.0;
    marker.points.push_back(p);*/
}

class rvizVisualizer
{
private:
    size_t this_index;
    std::shared_ptr<codian_td4_kinematics::TD4_Codian> codian_;
    std::vector<Vec3> elbows_now, wrists_now;
    Vec3 pose_now;
    ros::NodeHandle m_nh;
    visualization_msgs::Marker m_markerLine, m_markerEE;

    void run();
    void update_thread_viz();
    std::shared_ptr<CollisionCheck> m_collision_checker;

public:
    std::thread *thread_traj();
    nexus_types::Trajectory traj_;
    ros::Publisher vis_link_pub;
    ros::Publisher vis_ee_pub;
    rvizVisualizer(ros::NodeHandle &nh, size_t index, std::shared_ptr<CollisionCheck>);
    ~rvizVisualizer();
};

rvizVisualizer::rvizVisualizer(ros::NodeHandle &nh, size_t index, std::shared_ptr<CollisionCheck> collision_checker) : m_nh(nh), this_index(index), m_collision_checker(collision_checker)
{
    vis_link_pub = m_nh.advertise<visualization_msgs::Marker>("link_marker", 0);
    vis_ee_pub = m_nh.advertise<visualization_msgs::Marker>("EE_marker", 0);
    ros::Rate loop_rate(100);

    codian_ = std::make_shared<codian_td4_kinematics::TD4_Codian>(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>());
    ros::Time now = ros::Time::now();
    ros::Duration duration(0.001);
    std::vector<Vec3> tmp_vec;
    elbows_now.reserve(3);
    elbows_now.emplace_back(Vec3(0, 0, 0));
    elbows_now.emplace_back(Vec3(0, 0, 0));
    elbows_now.emplace_back(Vec3(0, 0, 0));

    wrists_now.reserve(3);
    wrists_now.emplace_back(Vec3(0, 0, 0));
    wrists_now.emplace_back(Vec3(0, 0, 0));
    wrists_now.emplace_back(Vec3(0, 0, 0));

    pose_now = home_pose;

    m_markerLine = marker_line_create(this_index / 3.0, this_index);
    m_markerEE = marker_cylinder_create(this_index / 3.0, this_index);

    codian_->get_elbow_points(home_pose, elbows_now);
    codian_->get_wrist_points(home_pose, wrists_now);

    traj_ = m_collision_checker->trajs_[this_index];
}

std::thread *rvizVisualizer::thread_traj()
{
    auto s = new std::thread([=]
                             { run(); });
    return s;
}

void rvizVisualizer::run()
{
    while (ros::ok())
    {
        ros::Time now = ros::Time::now();
        double nowd = now.toSec();
        int nowi = 0;

        for (int i = traj_.times.size(); i-- > 0;)
        {
            double time = m_collision_checker->relative_time(traj_.times[i], traj_.start_time);
            if (nowd > time)
            {
                nowi = i;
                break;
            }
        }
        codian_->get_elbow_points(traj_.j_positions[nowi], elbows_now);
        codian_->get_wrist_points(traj_.c_positions[nowi], wrists_now);
        pose_now = traj_.c_positions[nowi];

        update_thread_viz();
    }
}

void rvizVisualizer::update_thread_viz()
{
    marker_update(m_markerLine, elbows_now, wrists_now, shoulders);
    marker_update(m_markerEE, this_index, pose_now);

    vis_ee_pub.publish(m_markerEE);
    vis_link_pub.publish(m_markerLine);
}

class rviz_interface
{
public:
    // std::vector<rvizVisualizer* > ali;
    std::vector<std::thread *> threads;
    std::vector<rvizVisualizer> vis;
    ros::NodeHandle m_nh;
    size_t m_num_robots;
    std::shared_ptr<CollisionCheck> m_collision_checker;

    rviz_interface(ros::NodeHandle &nh, size_t &numer_robots, std::shared_ptr<CollisionCheck> collision_checker) : m_nh(nh), m_num_robots(numer_robots), m_collision_checker(collision_checker){};
    ~rviz_interface();
    void start();
    void update(const nexus_types::Trajectory &traj, const size_t index);
};

void rviz_interface::update(const nexus_types::Trajectory &traj, const size_t index)
{
    vis[index].traj_ = traj;
}

void rviz_interface::start()
{
    vis.reserve(m_num_robots);
    threads.reserve(m_num_robots);
    for (size_t i = 0; i < m_num_robots; i++)
    {
        rvizVisualizer *rv = new rvizVisualizer(m_nh, i, m_collision_checker);
        vis.emplace_back(*rv);
        // std::thread* w = new std::thread(vis[i].thread_traj());
        threads.emplace_back(vis[i].thread_traj());
    }
    // ali.push_back(new rvizVisualizer(m_nh,2));
}

rvizVisualizer::~rvizVisualizer()
{
    // std::cout << " decuns rvizVisualizer " << '\n';
}

rviz_interface::~rviz_interface()
{
    /*std::cout << " decuns rviz_interface " << '\n';
      //vis.reserve(m_num_robots);
      for (size_t i=0; i<m_num_robots; i++){
            std::cout << " i  " << i <<'\n';
          //delete (threads[i]);
        //threads[i]->~thread();
        // delete &(vis[i]);
        // vis[i].~rvizVisualizer();
        std::cout << " bad  "  <<'\n';
      }
      //delete ali[0];*/
}
