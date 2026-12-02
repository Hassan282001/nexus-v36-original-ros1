#include "time_projector.h"
#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <string>
#include <omp.h>

#include <filesystem>

namespace fs = std::filesystem;
// Function to broadcast a static transform
void broadcastStaticTransform(
    const std::string& parent_frame, // Frame ID of the parent frame
    const std::string& child_frame,  // Frame ID of the child frame
    const geometry_msgs::Vector3& translation, // Translation vector
    const geometry_msgs::Quaternion& rotation  // Rotation quaternion
) {
    static tf2_ros::StaticTransformBroadcaster static_broadcaster;
    geometry_msgs::TransformStamped static_transform_stamped;

    // Fill in the header information
    static_transform_stamped.header.stamp = ros::Time::now();
    static_transform_stamped.header.frame_id = parent_frame;
    static_transform_stamped.child_frame_id = child_frame;

    // Set the translation and rotation
    static_transform_stamped.transform.translation = translation;
    static_transform_stamped.transform.rotation = rotation;

    // Broadcast the transform
    static_broadcaster.sendTransform(static_transform_stamped);
}

int main(int argc, char* argv[])
{
    ros::init(argc, argv, "analyze_durations");
    ros::NodeHandle nh, pnh("~");

    // Example usage of the broadcastStaticTransform function
    geometry_msgs::Vector3 translation;
    translation.x = -0.710308222069;
    translation.y = -0.00179639198325;
    translation.z = 0.786880207221;

    geometry_msgs::Quaternion rotation;
    rotation.x = 0.00138020819392;
    rotation.y = 0.00258801327705;
    rotation.z = 0.999994303152;
    rotation.w = -0.00167059174663; // No rotation, identity quaternion

    std::string delta_frame_name = "mid_delta_base_frame";
    // Broadcasting a transform from "world" frame to "base_link" with the above translation and rotation
    broadcastStaticTransform("calibrate_base_footprint", delta_frame_name, translation, rotation);

    translation.x = 0;
    translation.y = 0;
    translation.z = 0.416910954;

    rotation.x = 0;
    rotation.y = 0;
    rotation.z = 0;
    rotation.w = 1; // No rotation, identity quaternion

    broadcastStaticTransform("base_footprint", "calibrate_base_footprint", translation, rotation);

    // Set parameters using the private NodeHandle before initializing TimeProjector
    pnh.setParam("delta_frame_name", delta_frame_name);

    geometry_msgs::Point delta_pose;

    uint8_t profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP;

    std::vector<double> max_velocity = {5, 5, 5};
    std::vector<double> max_acceleration = {35, 35, 35};

    // Constants for the grid
    const double GRID_MIN_DELTA = -0.4;
    const double GRID_MAX_DELTA = 0.4;
    
    const double GRID_MIN_TARGET = -0.4;
    const double GRID_MAX_TARGET = 0.4;

    const double GRID_STEP = 0.02; // Change this value for finer or coarser grid

    Eigen::VectorXd lin_vel(3);
    Eigen::VectorXd ang_vel(3);
    
    delta_pose.z = -0.58;
    std::vector<double> targets = {-0.63, -0.65, -0.67, -0.69, -0.71, -0.73, -0.75, -0.77, -0.79, -0.81, -0.83, -0.85, -0.87, -0.89};
    //std::vector<double> targets = {-0.76};
    
    CodianManager m_codian_manager;
    m_codian_manager.registerCodian(delta_frame_name);
    std::mutex file_mutex;  // Global mutex for file access

    for (const auto target_z : targets)
    {   
        std::ostringstream streamObj;
    
        streamObj << std::fixed;
        streamObj << std::setprecision(2);
        streamObj << -1*target_z;
        std::string strObj = streamObj.str();

        std::string new_directory = "/duration-analysis/" + strObj + "/";

        fs::path dir_path{new_directory};

        if (!fs::exists(dir_path)) {
            try {
                if (fs::create_directories(dir_path)) {
                    std::cout << "Directory created: " << dir_path << std::endl;
                } else {
                    std::cerr << "Failed to create directory: " << dir_path << std::endl;
                }
            } catch (const fs::filesystem_error& e) {
                std::cerr << e.what() << std::endl;
            }
        } else {
            std::cout << "Directory already exists: " << dir_path << std::endl;
        }


        for (double grid_x_delta = GRID_MIN_DELTA; grid_x_delta <= GRID_MAX_DELTA; grid_x_delta += GRID_STEP) {
            for (double grid_y_delta = GRID_MIN_DELTA; grid_y_delta <= GRID_MAX_DELTA; grid_y_delta += GRID_STEP) {
                
                delta_pose.x = grid_x_delta;
                delta_pose.y = grid_y_delta;
        
                //if (!m_codian_manager.isInWorkingArea(delta_pose.x, delta_pose.y, delta_pose.z)) continue;

                // Create a filename from the linear velocity's x-component
                std::ostringstream filename_stream;
                filename_stream << std::fixed << std::setprecision(2) << delta_pose.x << "_" << delta_pose.y << "_" << static_cast<int>(max_acceleration[0]) << "_" << "duration" << ".txt";
                std::string filename = filename_stream.str();

                // Define the old and new paths
                std::string old_path = filename;
                std::string new_path = new_directory + filename;
            
                // Check if file exists and delete it
                if (std::ifstream(new_path)) {
                    std::cout << "skipping " << new_path << '\n';
                    continue;
                }

            
                // Check if file exists and delete it
                if (std::ifstream(filename)) {
                    std::remove(filename.c_str()); // delete the file if it exists
                }

                // Open the file. No need to use std::ios::app since we're creating a new file.
                std::ofstream out_file(filename);
                if (!out_file.is_open()) {
                    std::cerr << "Unable to open file: " << filename << std::endl;
                    return 1; // Exit if the file cannot be opened
                }
        
                // Define the integer scale factor
                const int SCALE_FACTOR = 100;

                // Convert minimum, maximum, and step to scaled integers
                const int GRID_MIN_TARGET_INT = static_cast<int>(GRID_MIN_TARGET * SCALE_FACTOR);
                const int GRID_MAX_TARGET_INT = static_cast<int>(GRID_MAX_TARGET * SCALE_FACTOR);
                const int GRID_STEP_INT = static_cast<int>(GRID_STEP * SCALE_FACTOR);

                omp_set_num_threads(omp_get_num_procs());
                #pragma omp parallel for collapse(2)
                for (int grid_x_target_int = GRID_MIN_TARGET_INT; grid_x_target_int <= GRID_MAX_TARGET_INT; grid_x_target_int += GRID_STEP_INT) {
                    for (int grid_y_target_int = GRID_MIN_TARGET_INT; grid_y_target_int <= GRID_MAX_TARGET_INT; grid_y_target_int += GRID_STEP_INT) {
                        

                        std::shared_ptr<TimeProjector> m_time_projector;
                        m_time_projector = std::make_shared<TimeProjector>();

                        m_time_projector->m_trajectory_interface->checkWorkingArea(false);
                        m_time_projector->m_trajectory_interface->setExhaustiveDebug(false);
                        // Convert back to double for function call
                        double grid_x_target = static_cast<double>(grid_x_target_int) / SCALE_FACTOR;
                        double grid_y_target = static_cast<double>(grid_y_target_int) / SCALE_FACTOR;

                        uint8_t abort_condition;
                        double expected_duration, total_duration;
                        expected_duration = 0.0;
                        //if (!m_codian_manager.isInWorkingArea(grid_x_target, grid_y_target, target_z)) continue;                    
                        m_time_projector->getPredictedTime(delta_pose, 
                                                grid_x_target, grid_y_target, target_z, 
                                                profile_type, max_velocity, max_acceleration, 
                                                lin_vel, ang_vel, 
                                                expected_duration, total_duration, 
                                                abort_condition,
                                                false);
    
                        if (abort_condition != _abort_conditions_.NONE)
                        {
                            std::cout << "trajectory aborted! " << _abort_conditions_.to_string(abort_condition) << '\n';
                        }
                        else
                        {
                            if (expected_duration == 0)
                            {

                                std::cout << "trajectory code: " << _abort_conditions_.to_string(abort_condition) << '\n';
                                std::cout << delta_pose.x << " "
                                        << delta_pose.y << " "
                                        << delta_pose.z << " "
                                        << grid_x_target << " "
                                        << grid_y_target << " "
                                        << target_z << " "
                                        << expected_duration << std::endl;
                                throw std::logic_error("expected duration invalid");
                            }
                            
                            {
                                std::lock_guard<std::mutex> guard(file_mutex);

                                out_file << delta_pose.x << " "
                                        << delta_pose.y << " "
                                        << delta_pose.z << " "
                                        << grid_x_target << " "
                                        << grid_y_target << " "
                                        << target_z << " "
                                        << expected_duration << std::endl;

                                //std::cout << "Data appended to " << filename << std::endl;
                            }
                    

                        }
                        
                    }

                }
                
                
                std::cout << "closing file! " << filename << '\n';
                out_file.close();
                
                std::cout << "moving to " << new_path << '\n';
                
                // Move the file
                if (std::rename(old_path.c_str(), new_path.c_str()) != 0) {
                    std::perror("Error moving file"); // Use perror to print the error
                    return 1; // Exit if the file cannot be moved
                }
                
            }
        }
    }
    

    return 0;
}
