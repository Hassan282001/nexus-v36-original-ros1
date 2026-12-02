#include <ros/ros.h>
#include "codian_manager.h"
#include "grid_search.h"

void transformStaticPoint(const double &x, const double &y, const double &z, const std::string &from, const std::string &to, geometry_msgs::PointStamped &point_out, const tf::TransformListener& listener)
{

    geometry_msgs::PointStamped point_in;
    point_in.header.frame_id = from;
    point_in.header.stamp = ros::Time(0);
    point_in.point.x = x;
    point_in.point.y = y;
    point_in.point.z = z;
    listener.transformPoint(to, point_in, point_out);
}

void transformAndProject(double &x_delta, double &y_delta, double &z_delta, 
                         const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, const double &dt,
                         std::string delta_frame_name, const tf::TransformListener& listener)
{
    geometry_msgs::PointStamped b_point;
    std::string from = delta_frame_name;
    std::string to = "base_footprint";

    transformStaticPoint(x_delta, y_delta, z_delta, from, to, b_point, listener);

    Eigen::VectorXd landmark_location(4);
    landmark_location << b_point.point.x, b_point.point.y, b_point.point.z, 1;

    Eigen::VectorXd predicted = getPredictedLocation(landmark_location, lin_vel, ang_vel, dt);

    geometry_msgs::PointStamped d_point;
    from = "base_footprint";
    to = delta_frame_name;

    transformStaticPoint(predicted(0), predicted(1), predicted(2), from, to, d_point, listener);

    x_delta = d_point.point.x;
    y_delta = d_point.point.y;
    z_delta = d_point.point.z;
}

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

bool process(double grid_x, double grid_y, double target_z, 
            geometry_msgs::Point delta_pose,
            Eigen::VectorXd& lin_vel, Eigen::VectorXd& ang_vel,
            GridSearch& grid_search,
            std::string delta_frame_name,
            tf::TransformListener& listener
        )
{
       
    CodianManager m_codian_manager;
    m_codian_manager.registerCodian(delta_frame_name);

    double original_target_x = grid_x;
    double original_target_y = grid_y;
    double original_target_z = target_z;

    if (!(m_codian_manager.isInWorkingArea(original_target_x, original_target_y, original_target_z)))
    {
        return false;
    }

    std::cout << "delta pose " << delta_pose.x << ' ' << delta_pose.y  << ' ' << delta_pose.z << '\n';
    std::cout << "target " << original_target_x << ' ' << original_target_y  << ' ' << original_target_z << '\n';

    geometry_msgs::PointStamped point_out;
    transformStaticPoint(original_target_x, original_target_y, original_target_z, delta_frame_name, "base_footprint", point_out, listener);
    double original_target_y_base = point_out.point.y;

    std::pair<double, double> back_of_working_area;
    m_codian_manager.getIntersectionOfBackOfWA(original_target_y_base, back_of_working_area);

    double min_error_x, min_error_y, min_error_z;

    auto start = std::chrono::high_resolution_clock::now();

    double min_error;
    double t_spline;
    grid_search.findMinError(original_target_x, original_target_y, original_target_z,
                  back_of_working_area.first, back_of_working_area.second, original_target_z,
                  delta_pose,
                  lin_vel, ang_vel,
                  min_error_x, min_error_y, min_error_z, min_error, t_spline) ;

    auto stop = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    std::cout << "Time taken to find minimum: " << duration.count() << " microseconds" << std::endl;
    std::cout << "min_error_target " << min_error_x << ' ' << min_error_y << ' ' << min_error_z << ' ' << original_target_z << " : " << min_error << '\n';

}

std::unique_ptr<GridSearch> initGridSearch(ros::NodeHandle& pnh/* Other necessary parameters */) {
    // Directly return a new instance of GridSearch
    return std::make_unique<GridSearch>(pnh/* initialization parameters */);
}

int main(int argc, char* argv[])
{
    ros::init(argc, argv, "sample_errors");
    ros::NodeHandle nh, pnh("~");

    tf::TransformListener listener;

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
    pnh.setParam("duration_file_folder", "/home/jad/Documents/code/robot-bcs/src/nexus_controllers/config");

    geometry_msgs::Point delta_pose;
    double target_x, target_y, target_z;
    
    // Constants for the grid
    Eigen::VectorXd lin_vel(3);
    lin_vel << 0.4, 0, 0;
    
    Eigen::VectorXd ang_vel(3);
    ang_vel << 0, 0, 0;
    
    uint8_t abort_condition;
    double total_duration;

    delta_pose.x = 0;
    delta_pose.y = 0;
    delta_pose.z = -0.58;
    
    // Using unique_ptr to manage GridSearch objects
    std::unique_ptr<GridSearch> grid_search, grid_search2, grid_search3;

    // Create threads for parallel initialization
    std::thread t1([&]() { grid_search = initGridSearch(pnh/* Other necessary arguments */); });
    std::thread t2([&]() { grid_search2 = initGridSearch(pnh/* Other necessary arguments */); });
    std::thread t3([&]() { grid_search3 = initGridSearch(pnh/* Other necessary arguments */); });

    // Wait for the threads to complete
    t1.join();
    t2.join();
    t3.join();

    std::cout << grid_search->get_proposed_duration(0.3, 0.0, -0.76, delta_pose) << '\n';
    std::cout << grid_search2->get_proposed_duration(0.3, 0.0, -0.76, delta_pose) << '\n';
    std::cout << grid_search3->get_proposed_duration(0.3, 0.0, -0.76, delta_pose) << '\n';
    
    std::cout << grid_search->get_proposed_duration(0.0, 0.0, -0.76, delta_pose) << '\n';
    std::cout << grid_search2->get_proposed_duration(0.0, 0.0, -0.76, delta_pose) << '\n';
    std::cout << grid_search3->get_proposed_duration(0.0, 0.0, -0.76, delta_pose) << '\n';
    
    std::cout << grid_search->get_proposed_duration(-0.3, 0.0, -0.76, delta_pose) << '\n';
    std::cout << grid_search2->get_proposed_duration(-0.3, 0.0, -0.76, delta_pose) << '\n';
    std::cout << grid_search3->get_proposed_duration(-0.3, 0.0, -0.76, delta_pose) << '\n';
    

    for (double value = -0.61; value >= -0.91; value -= 0.01) {
        std::cout << "looking for " << 0.3 << ' ' << 0.0  << ' ' <<  value << '\n';
        std::cout << grid_search->get_proposed_duration(0.3, 0.0, value, delta_pose) << '\n';
    }

    process(0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.4, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(0.0, 0.3, -0.78, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );

    delta_pose.x = 0.15;
    delta_pose.y = 0.15;
    delta_pose.z = -0.58;

    std::cout << '\n';

    process(0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.4, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(0.0, 0.3, -0.78, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );

    delta_pose.x = -0.15;
    delta_pose.y = 0.15;
    delta_pose.z = -0.58;
    
    std::cout << '\n';

    process(0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.4, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(0.0, 0.3, -0.78, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    delta_pose.x = -0.15;
    delta_pose.y = -0.15;
    delta_pose.z = -0.58;
    
    std::cout << '\n';

    process(0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.4, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(0.0, 0.3, -0.78, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );

    delta_pose.x = 0.15;
    delta_pose.y = -0.15;
    delta_pose.z = -0.58;
    
    std::cout << '\n';

    process(0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.3, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(-0.4, 0.0, -0.76, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    std::cout << '\n';
    process(0.0, 0.3, -0.78, 
        delta_pose,
        lin_vel, ang_vel,
        (*grid_search),
        delta_frame_name,
        listener
    );
    
    return 0;
}