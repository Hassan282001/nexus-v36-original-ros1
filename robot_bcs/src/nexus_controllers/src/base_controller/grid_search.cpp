#include "grid_search.h"
// Function to interpolate between two points
void interpolate(double point1_x, double point1_y, double point1_z,
                 double point2_x, double point2_y, double point2_z,
                 double t, double &result_x, double &result_y, double &result_z) {
    result_x = point1_x + t * (point2_x - point1_x);
    result_y = point1_y + t * (point2_y - point1_y);
    result_z = point1_z + t * (point2_z - point1_z);
}

GridSearch::GridSearch(ros::NodeHandle& pnh) : m_pnh(pnh)
{
    std::string duration_file_folder;
    m_pnh.getParam("duration_file_folder", duration_file_folder);
    m_pnh.getParam("delta_frame_name", m_delta_frame_name);

    boost::filesystem::path dir(duration_file_folder);
    boost::filesystem::directory_iterator end_itr;

    // Regular expression to match files of the format <num>_grid.dat, where <num> can be a negative number
    std::regex pattern("(-?[0-9]+(?:\\.[0-9]+)?)_grid\\.dat");

    // Iterate through the directory
    for (boost::filesystem::directory_iterator itr(dir); itr != end_itr; ++itr) {
        if (boost::filesystem::is_regular_file(itr->path())) {
            std::string filename = itr->path().filename().string();
            std::smatch match;

            // Check if the file name matches the pattern
            if (std::regex_match(filename, match, pattern)) {
                double num = std::stod(match[1].str());
                std::string file_path = itr->path().string();

                // Create an OuterGrid object and store it in the map
                m_outer_grids[num] = std::make_shared<OuterGrid>(0.02, 41, file_path);
                m_outer_grids[num]->read_values_from_file();
                ROS_INFO("[GridSearch]: %s: Read Values from File %s!", m_delta_frame_name.c_str(), file_path.c_str());
            }
        }
    }
    
}

double GridSearch::get_proposed_duration(double proposed_target_x, double proposed_target_y, double proposed_target_z, const geometry_msgs::Point& delta_pose)
{
    
    double proposed_duration = 0.0;
    auto it_lower = m_outer_grids.lower_bound(proposed_target_z);
    auto it_upper = m_outer_grids.upper_bound(proposed_target_z);

    if (it_lower == m_outer_grids.end()) {
        
        proposed_duration = (--it_lower)->second->bilinear_interpolation(delta_pose.x, delta_pose.y, proposed_target_x, proposed_target_y);

    } else if (it_lower == m_outer_grids.begin()) {

        proposed_duration = it_lower->second->bilinear_interpolation(delta_pose.x, delta_pose.y, proposed_target_x, proposed_target_y);

    } else {
        auto it_prev = std::prev(it_lower);
        double key_prev = it_prev->first;
        double key_next = it_lower->first;
        
        if (key_prev == proposed_target_z)
        {
            proposed_duration = it_prev->second->bilinear_interpolation(delta_pose.x, delta_pose.y, proposed_target_x, proposed_target_y);
        }
        else if (key_next == proposed_target_z)
        {
            proposed_duration = it_lower->second->bilinear_interpolation(delta_pose.x, delta_pose.y, proposed_target_x, proposed_target_y);
        }
        else
        {
            double duration1 = it_prev->second->bilinear_interpolation(delta_pose.x, delta_pose.y, proposed_target_x, proposed_target_y);
            double duration2 = it_lower->second->bilinear_interpolation(delta_pose.x, delta_pose.y, proposed_target_x, proposed_target_y);

            proposed_duration = duration1 + (proposed_target_z - key_prev) / (key_next - key_prev) * (duration2 - duration1);

        }

    }

    if (proposed_duration == 0) throw std::runtime_error("proposed_duration is 0");
    
    return proposed_duration;
    
}

std::pair<double, double> GridSearch::get_error(double original_target_x, double original_target_y, double original_target_z, 
                                                double proposed_target_x, double proposed_target_y, double proposed_target_z,
                                                const geometry_msgs::Point& delta_pose,
                                                const Eigen::VectorXd& lin_vel, const Eigen::VectorXd& ang_vel
                 )
{

    double proposed_duration = get_proposed_duration(proposed_target_x, proposed_target_y, proposed_target_z, delta_pose);
    
    double resultant_location_x = original_target_x;
    double resultant_location_y = original_target_y;
    double resultant_location_z = original_target_z;
    
    transformAndProject(resultant_location_x, resultant_location_y, resultant_location_z, lin_vel, ang_vel, m_delta_frame_name, "base_footprint", proposed_duration, m_listener);
    
    return std::make_pair(resultant_location_x - proposed_target_x, resultant_location_y - proposed_target_y);
}

// Binary Search function to find the point with the smallest error
void GridSearch::findMinError(double point1_x, double point1_y, double point1_z,
                  double point2_x, double point2_y, double point2_z,
                  const geometry_msgs::Point& delta_pose,
                  const Eigen::VectorXd& lin_vel, const Eigen::VectorXd& ang_vel,
                  double &min_error_x, double &min_error_y, double& min_error_z, double& min_err, double& t_spline) 
{
    
    double left = 0.0;
    double right = 1.0;
    double tolerance = 5e-3;  // Set the precision of the search

    int num_iter = 0;

    while (right - left > tolerance) {
        double mid1 = left + (right - left) / 3;
        double mid2 = right - (right - left) / 3;

        double mid1_x, mid1_y, mid2_x, mid2_y, mid1_z, mid2_z;
        interpolate(point1_x, point1_y, point1_z, point2_x, point2_y, point2_z, mid1, mid1_x, mid1_y, mid1_z);
        interpolate(point1_x, point1_y, point1_z, point2_x, point2_y, point2_z, mid2, mid2_x, mid2_y, mid2_z);

        std::pair<double, double> error_xy_1 = get_error(point1_x,  point1_y,  point1_z, 
                                                        mid1_x,  mid1_y,  mid1_z,
                                                        delta_pose,
                                                        lin_vel, ang_vel);
        double error1 = pow(error_xy_1.first, 2) + pow(error_xy_1.second, 2);
        
        std::pair<double, double> error_xy_2 = get_error(point1_x,  point1_y,  point1_z, 
                                                        mid2_x, mid2_y,  mid2_z,
                                                        delta_pose,
                                                        lin_vel, ang_vel);
        double error2 = pow(error_xy_2.first, 2) + pow(error_xy_2.second, 2);

        if (error1 < error2) {
            right = mid2;
        } else {
            left = mid1;
        }
        
        num_iter++;
        if (num_iter > 20)
        {
            ROS_FATAL_STREAM("[GridSearch::findMinError]: exceeded allowable number of iterations for delta pose " << delta_pose.x << ' ' << delta_pose.y << ' ' << delta_pose.z << " to " << point1_x << ' ' << point1_y << ' ' << point1_z << " lin vel " << ' ' << lin_vel[0]);
            break;
        }
    }

    // Interpolating the final point
    interpolate(point1_x, point1_y, point1_z, point2_x, point2_y, point2_z, (left + right) / 2, min_error_x, min_error_y, min_error_z);

    std::pair<double, double> min_error = get_error(point1_x,  point1_y,  point1_z, 
                                                    min_error_x, min_error_y,  min_error_z,
                                                    delta_pose,
                                                    lin_vel, ang_vel);
                                                
    t_spline = get_proposed_duration(min_error_x, min_error_y, min_error_z, delta_pose);
    min_err = sqrt(pow(min_error.first, 2) + pow(min_error.second, 2));
}