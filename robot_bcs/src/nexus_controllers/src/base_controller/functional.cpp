#include "controller.h"
#include "modern_robotics/modern_robotics.h"

void Controller::updatePoints(nexus_msgs::objectPoints &measurements, 
                              std::vector<int> &working_area_measurement_index,
                              PreviousPointChecker& attempted_previous_point_checker,
                              PreviousPointChecker& abandoned_previous_point_checker,
                              PreviousPointChecker& collision_point_checker
                              )
{

    if (!measurements.boxes.size())
        return;

    
    attempted_previous_point_checker.filterWithChecker(measurements);
    abandoned_previous_point_checker.filterWithChecker(measurements);
    collision_point_checker.filterWithChecker(measurements);
    
    for (int i = 0; i < measurements.boxes.size(); i++)
    {
        working_area_measurement_index.push_back(i);
    }
}

int Controller::getRandomNextPoint(const nexus_msgs::objectPoints &measurements, const std::vector<int> &working_area_measurement_index)
{

    std::random_device rd;                                                               // obtain a random number from hardware
    std::mt19937 gen(rd());                                                              // seed the generator
    std::uniform_int_distribution<> distr(0, working_area_measurement_index.size() - 1); // define the range
    int idx = distr(gen);
    assert(idx < working_area_measurement_index.size());
    return working_area_measurement_index[idx];
}

int Controller::getNearestToGripper(const nexus_msgs::objectPoints &measurements, const std::vector<int> &working_area_measurement_index)
{

    double query_pt[3];
    {
        std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
        query_pt[0] = m_delta_pose->x;
        query_pt[1] = m_delta_pose->y;
        query_pt[2] = m_delta_pose->z;
    }

    // TODO  test this 2D use
    return getNearest<2>(measurements, working_area_measurement_index, query_pt);
}


std::pair<int, bool> Controller::getFurthestBack(const nexus_msgs::objectPoints& weed_measurements, 
                                                const std::vector<int>& working_area_weed_measurement_index, 
                                                const nexus_msgs::objectPoints& crop_measurements, 
                                                const std::vector<int>& working_area_crop_measurement_index, 
                                                bool thinning) {
    double min_z = std::numeric_limits<double>::max();
    std::pair<int, bool> min_info = {-1, false}; // Default to -1 and false indicating not found or first list.

    // Check first objectPoints
    for (size_t i = 0; i < working_area_weed_measurement_index.size(); i++) {
        double z = weed_measurements.boxes[working_area_weed_measurement_index[i]].base[0];
        if (z < min_z) {
            min_z = z;
            min_info = {working_area_weed_measurement_index[i], false};
        }
    }

    // If use_both is true, also check second objectPoints
    if (thinning) {
        for (size_t i = 0; i < working_area_crop_measurement_index.size(); i++) {
            double z = crop_measurements.boxes[working_area_crop_measurement_index[i]].base[0];
            if (z < min_z) {
                min_z = z;
                min_info = {working_area_crop_measurement_index[i], true};
            }
        }
    }

    return min_info;
}

bool Controller::findGripperNeighbors(const nexus_msgs::objectPoints &weed_measurements, const nexus_msgs::objectPoints &crop_measurements, const int idx, std::vector<int> &weed_index, std::vector<int> &crop_index, const std::vector<int> &working_area_measurement_index) const
{
    double query_pt[2];
    query_pt[0] = weed_measurements.boxes[idx].delta[0];
    query_pt[1] = weed_measurements.boxes[idx].delta[1];

    const double radius = pow(m_gripper_length, 2);
    findNeighbors<2>(weed_measurements, query_pt, working_area_measurement_index, radius, weed_index);

    if (!weed_index.size())
    {
        ROS_FATAL("Weed index should never be zero size here");
        ROS_FATAL_STREAM("query " << query_pt[0] << ' ' << query_pt[1]);
        ROS_FATAL_STREAM("radius " << radius);

        size_t N = working_area_measurement_index.size();

        for (size_t i = 0; i < N; i++)
        {
            ROS_FATAL_STREAM("searching " << weed_measurements.boxes[working_area_measurement_index[i]].delta[0] << ' ' << weed_measurements.boxes[working_area_measurement_index[i]].delta[1]);
        }

        return false;
    }

    std::vector<int> input_crop_indices(crop_measurements.boxes.size());
    std::iota(input_crop_indices.begin(), input_crop_indices.end(), 0);
    findNeighbors<2>(crop_measurements, query_pt, input_crop_indices, radius, crop_index);
    return true;
}



std::vector<double> Controller::getBaseTwist()
{

    std::vector<double> twist_base;
    {
        std::lock_guard<std::mutex> scoped_lock(m_odom_lock);

        if (m_use_average_velocity_projection)
        {
            twist_base.push_back(0);
            twist_base.push_back(0);
            //twist_base.push_back(m_vyaw_average);
            twist_base.push_back(0);
            twist_base.push_back(m_vx_average);
            //twist_base.push_back(m_vy_average);
            twist_base.push_back(0);
            twist_base.push_back(0);
        }
        else
        {
            twist_base.push_back(0);
            twist_base.push_back(0);
            //twist_base.push_back(m_odom->twist.twist.angular.z);
            twist_base.push_back(0);
            twist_base.push_back(m_odom->twist.twist.linear.x);
            //twist_base.push_back(m_odom->twist.twist.linear.y);
            twist_base.push_back(0);
            twist_base.push_back(0);
        }
    }

    return twist_base;
}

void Controller::getProjectionVelocity(Eigen::VectorXd& lin_vel, Eigen::VectorXd& ang_vel, const ros::Time &reference_stamp)
{

    std::lock_guard<std::mutex> scoped_lock(m_odom_lock);
    if (m_use_average_velocity_projection)
    {
        if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_EXCEPT_Z)
        {
            lin_vel << double(m_vx_average), double(m_vy_average), 0; 
            ang_vel << double(m_vroll_average), double(m_vpitch_average), double(m_vyaw_average);
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_FULL)
        {
            lin_vel << double(m_vx_average), double(m_vy_average), double(m_vz_average);
            ang_vel << double(m_vroll_average), double(m_vpitch_average), double(m_vyaw_average);
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_YAW)
        {
            lin_vel << double(m_vx_average), 0, 0;
            ang_vel << 0, 0, double(m_vyaw_average);
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_Y_YAW)
        {
            lin_vel << double(m_vx_average), double(m_vy_average), 0;
            ang_vel << 0, 0, double(m_vyaw_average);
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X)
        {
            lin_vel << double(m_vx_average), 0, 0;
            ang_vel << 0, 0, 0;
        }
    }
    else if (m_use_velocity_buffer)
    {

        bool ret = m_velocity_buffer->queryVelocity(reference_stamp.toSec());

        if (!ret)
        {
            ROS_FATAL("Could not Query Velocity in Velocity Buffer, using most recent value");
            if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_EXCEPT_Z)
            {
                lin_vel << m_odom->twist.twist.linear.x, m_odom->twist.twist.linear.y, 0;
                ang_vel << m_odom->twist.twist.angular.x, m_odom->twist.twist.angular.y, m_odom->twist.twist.angular.z;
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_FULL)
            {
                lin_vel << m_odom->twist.twist.linear.x, m_odom->twist.twist.linear.y, m_odom->twist.twist.linear.z;
                ang_vel << m_odom->twist.twist.angular.x, m_odom->twist.twist.angular.y, m_odom->twist.twist.angular.z;
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_YAW)
            {
                lin_vel << m_odom->twist.twist.linear.x, 0, 0;
                ang_vel << 0, 0, m_odom->twist.twist.angular.z;
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_Y_YAW)
            {
                lin_vel << m_odom->twist.twist.linear.x, m_odom->twist.twist.linear.y, 0;
                ang_vel << 0, 0, m_odom->twist.twist.angular.z;
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X)
            {
                lin_vel << m_odom->twist.twist.linear.x, 0, 0;
                ang_vel << 0, 0, 0;
            }
        }
        else
        {
            if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_EXCEPT_Z)
            {
                lin_vel << double(m_velocity_buffer->getLinX()), double(m_velocity_buffer->getLinY()), 0;
                ang_vel << double(m_velocity_buffer->getAngX()), double(m_velocity_buffer->getAngY()), double(m_velocity_buffer->getAngZ());
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_FULL)
            {
                lin_vel << double(m_velocity_buffer->getLinX()), double(m_velocity_buffer->getLinY()), double(m_velocity_buffer->getLinZ());
                ang_vel << double(m_velocity_buffer->getAngX()), double(m_velocity_buffer->getAngY()), double(m_velocity_buffer->getAngZ());
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_YAW)
            {
                lin_vel << double(m_velocity_buffer->getLinX()), 0, 0;
                ang_vel << 0, 0, double(m_velocity_buffer->getAngZ());
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_Y_YAW)
            {
                lin_vel << double(m_velocity_buffer->getLinX()), double(m_velocity_buffer->getLinY()), 0;
                ang_vel << 0, 0, double(m_velocity_buffer->getAngZ());
            }
            else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X)
            {
                lin_vel << double(m_velocity_buffer->getLinX()), 0, 0;
                ang_vel << 0, 0, 0;
            }
        }
    }
    else
    {
        if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_EXCEPT_Z)
        {
            lin_vel << m_odom->twist.twist.linear.x, m_odom->twist.twist.linear.y, 0;
            ang_vel << m_odom->twist.twist.angular.x, m_odom->twist.twist.angular.y, m_odom->twist.twist.angular.z;
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_FULL)
        {
            lin_vel << m_odom->twist.twist.linear.x, m_odom->twist.twist.linear.y, m_odom->twist.twist.linear.z;
            ang_vel << m_odom->twist.twist.angular.x, m_odom->twist.twist.angular.y, m_odom->twist.twist.angular.z;
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_YAW)
        {
            lin_vel << m_odom->twist.twist.linear.x, 0, 0;
            ang_vel << 0, 0, m_odom->twist.twist.angular.z;
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_Y_YAW)
        {
            lin_vel << m_odom->twist.twist.linear.x, m_odom->twist.twist.linear.y, 0;
            ang_vel << 0, 0, m_odom->twist.twist.angular.z;
        }
        else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X)
        {
            lin_vel << m_odom->twist.twist.linear.x, 0, 0;
            ang_vel << 0, 0, 0;
        }
    }
    
}
