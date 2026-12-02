#include "slam.h"

template <typename T>
void SLAMBASE::publish_image(const sensor_msgs::Image &image_msg, T &landmark_structure, const std::vector<std::pair<int, int>> &current_association)
{

    cv_bridge::CvImagePtr cv_img;
    try
    {
        cv_img = cv_bridge::toCvCopy(image_msg);
    }
    catch (cv_bridge::Exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    cv::Mat cv_img_bgr;
    if (image_msg.encoding == "bayer_rggb8")
    {
        cv::cvtColor(cv_img->image, cv_img_bgr, cv::COLOR_BayerBG2BGR);
    }
    else if (image_msg.encoding == "bgr8")
    {
        cv_img_bgr = cv_img->image;
    }
    else if (image_msg.encoding == "rgb8")
    {
        cv::cvtColor(cv_img->image, cv_img_bgr, cv::COLOR_RGB2BGR);
    }
    else
    {
        ROS_FATAL("Colorspace conversion non implemented. Skip...");
        return;
    }

    float font_scale = 1.0;
    float thickness = 1.0;

    for (auto it = current_association.begin(); it != current_association.end(); ++it)
    {

        const size_t lm_idx = it->first;

        const int reliability_count = landmark_structure.get_landmark_reliability_count(lm_idx);

        if (!(m_confidence_count == 0) && m_negative_information)
        {
            if (reliability_count < m_confidence_count)
            {
                continue;
            }
        }

        cv::Scalar color;

        const int16_t &cls = landmark_structure.get_landmark_class(lm_idx);
        const int id = landmark_structure.get_landmark_id(lm_idx);
        const double &u = landmark_structure.get_landmark_u_coordinate(lm_idx);
        const double &v = landmark_structure.get_landmark_v_coordinate(lm_idx);

        if (cls == 2)
            color = cv::Scalar(255, 0, 0);
        else if (cls == 1)
            color = cv::Scalar(0, 0, 255);

        std::string str = std::to_string(id) + ":" + std::to_string(reliability_count);

        cv::putText(cv_img_bgr, str, cv::Point(static_cast<int>(u), static_cast<int>(v)), cv::FONT_HERSHEY_COMPLEX_SMALL, font_scale, color, thickness);
    }

    sensor_msgs::ImagePtr img_msg = cv_bridge::CvImage(image_msg.header, "bgr8", cv_img_bgr).toImageMsg();
    image_repub_.publish(img_msg);
}

// needs robot pose
// landmark structutre
// current association

template <typename T>
void SLAMBASE::viz_data_association(const std::vector<std::pair<int, int>> &current_association,
                                    T &landmark_structure,
                                    VectorXd &robot_pose)
{
    geometry_msgs::Point pointRobotPose;

    pointRobotPose.x = robot_pose(0);
    pointRobotPose.y = robot_pose(1);

    if (!m_twod_mode)
        pointRobotPose.z = robot_pose(2);

    // visualization of the data association
    visualization_msgs::MarkerArray ma;
    visualization_msgs::Marker line_strip;

    line_strip.header.frame_id = m_parent_frame;
    line_strip.header.stamp = m_stampCurrentUpdate;

    line_strip.id = 0;
    line_strip.type = visualization_msgs::Marker::LINE_STRIP;
    line_strip.action = visualization_msgs::Marker::ADD;

    line_strip.lifetime = ros::Duration(0);
    line_strip.pose.position.x = 0;
    line_strip.pose.position.y = 0;
    line_strip.pose.position.z = 0;
    line_strip.pose.orientation.x = 0.0;
    line_strip.pose.orientation.y = 0.0;
    line_strip.pose.orientation.z = 0.0;
    line_strip.pose.orientation.w = 1.0;
    line_strip.scale.x = 0.002; // line uses only x component
    line_strip.scale.y = 0.0;
    line_strip.scale.z = 0.0;
    line_strip.color.a = 1.0;

    ma.markers.resize(current_association.size());

    for (auto it = current_association.begin(); it != current_association.end(); ++it)
    {

        const int idxPred = it->first;
        const int16_t &cls = landmark_structure.get_landmark_class(idxPred);

        double *lmpose = landmark_structure.get_landmark_pose(idxPred);

        if (cls == 2)
        {
            line_strip.color.r = 1.0;
            line_strip.color.g = 0.0;
            line_strip.color.b = 0.0;
        }
        else if (cls == 1)
        {
            line_strip.color.r = 0.0;
            line_strip.color.g = 1.0;
            line_strip.color.b = 0.0;
        }
        else
        {
            line_strip.color.r = 1.0;
            line_strip.color.g = 1.0;
            line_strip.color.b = 1.0;
        }

        line_strip.points.clear();
        line_strip.points.push_back(pointRobotPose);
        geometry_msgs::Point pointLm;
        pointLm.x = *(lmpose);
        pointLm.y = *(lmpose + 1);
        pointLm.z = *(lmpose + 2);

        line_strip.points.push_back(pointLm);
        ma.markers.push_back(line_strip);
        line_strip.id++;
    }

    if (ma.markers.size())
    {
        m_data_association_viz_pub.publish(ma);
    }
}

void FastSLAM_BASE::publish_landmarks(Particle &particle, const mrpt::poses::CPose3D &averge_pose)
{

    if (m_broadcast_transform)
    {
        broadcast_tf(averge_pose);
    }

    publish_map_and_association_landmarks<Landmarks, my_kd_tree_t>(particle.lms(), particle.xv(), particle.current_world_to_camera_transform, particle.neg_info_indices_dists, particle.current_association);

}

void SLAMBASE::publish_neg_info_camera_area(std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform, std::map<std::string, double> &distance_map)
{
    visualization_msgs::Marker cameraMarker;

    cameraMarker.header.frame_id = m_parent_frame;
    cameraMarker.header.stamp = m_stampCurrentUpdate;
    cameraMarker.type = visualization_msgs::Marker::CUBE;
    cameraMarker.action = visualization_msgs::Marker::ADD;

    cameraMarker.id = -1;
    cameraMarker.color.a = .3;
    cameraMarker.color.r = 1.0;
    cameraMarker.color.g = 0.0;
    cameraMarker.color.b = 1.0;

    std::map<std::string, ros::Publisher>::iterator it = m_negative_information_box_visual_pub.begin();
    while (!(it == m_negative_information_box_visual_pub.end()))
    {

        tf::StampedTransform camera_to_query;
        camera_to_query.setIdentity();
        double depth = distance_map[it->first];
        camera_to_query.setOrigin(tf::Vector3(0.0, 0.0, depth));

        tf::Transform world_to_query = current_world_to_camera_transform[it->first] * camera_to_query;
        world_to_query.setRotation(world_to_query.getRotation().normalize());

        geometry_msgs::Pose pose_msg;
        tf::poseTFToMsg(world_to_query, pose_msg);

        cameraMarker.pose = pose_msg;

        cameraMarker.scale.x = m_negative_info_box[it->first][0] * 2;
        cameraMarker.scale.y = m_negative_info_box[it->first][1] * 2;
        cameraMarker.scale.z = m_negative_info_box[it->first][2] * 2;

        (*it).second.publish(cameraMarker);

        ++it;
    }
}

void SLAMBASE::publish_kd_camera_area(std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform, std::map<std::string, double> &distance_map)
{

    visualization_msgs::Marker cameraMarker;

    cameraMarker.header.frame_id = m_parent_frame;
    cameraMarker.header.stamp = m_stampCurrentUpdate;
    cameraMarker.type = visualization_msgs::Marker::CUBE;
    cameraMarker.action = visualization_msgs::Marker::ADD;

    cameraMarker.id = -1; // Because this is on a separate channel, things should be fine with any consistent id, but -1 is unused and therefor (theoretically) safe.
    cameraMarker.color.a = .3;
    cameraMarker.color.r = 0.0;
    cameraMarker.color.g = 1.0;
    cameraMarker.color.b = 0.0;

    std::map<std::string, ros::Publisher>::iterator it = m_kd_box_visual_pub.begin();
    while (!(it == m_kd_box_visual_pub.end()))
    {
        tf::StampedTransform camera_to_query;
        camera_to_query.setIdentity();
        double depth = distance_map[it->first];
        camera_to_query.setOrigin(tf::Vector3(0.0, 0.0, depth));

        tf::Transform world_to_query = current_world_to_camera_transform[it->first] * camera_to_query;

        world_to_query.setRotation(world_to_query.getRotation().normalize());
        geometry_msgs::Pose pose_msg;
        tf::poseTFToMsg(world_to_query, pose_msg);

        cameraMarker.pose = pose_msg;
        cameraMarker.scale.x = m_kd_box[it->first][0] * 2;
        cameraMarker.scale.y = m_kd_box[it->first][1] * 2;
        cameraMarker.scale.z = m_kd_box[it->first][2] * 2;

        (*it).second.publish(cameraMarker);

        ++it;
    }
}

void SLAMBASE::publish_kd_radius(VectorXd &robotpose)
{
    visualization_msgs::Marker cameraMarker;

    cameraMarker.header.frame_id = m_parent_frame;
    cameraMarker.header.stamp = m_stampCurrentUpdate;
    cameraMarker.type = visualization_msgs::Marker::SPHERE;
    cameraMarker.action = visualization_msgs::Marker::ADD;

    cameraMarker.id = -1; // Because this is on a separate channel, things should be fine with any consistent id, but -1 is unused and therefor (theoretically) safe.
    cameraMarker.color.a = .3;
    cameraMarker.color.r = 0.0;
    cameraMarker.color.g = 1.0;
    cameraMarker.color.b = 0.0;

    geometry_msgs::Pose pose_msg;

    pose_msg.position.x = robotpose(0);
    pose_msg.position.y = robotpose(1);
    if (!m_twod_mode)
        pose_msg.position.z = robotpose(2);

    pose_msg.orientation.x = 0;
    pose_msg.orientation.y = 0;
    pose_msg.orientation.z = 0;
    pose_msg.orientation.w = 1;

    cameraMarker.pose = pose_msg;
    cameraMarker.scale.x = m_landmark_filter_radius * 2;
    cameraMarker.scale.y = m_landmark_filter_radius * 2;
    cameraMarker.scale.z = m_landmark_filter_radius * 0.001;

    m_landmark_kd_radius_point_pub.publish(cameraMarker);
}

void SLAMBASE::delete_rviz_landmarks()
{
    if (m_state_viz_pub.getNumSubscribers() || m_data_association_viz_pub.getNumSubscribers())
    {
        visualization_msgs::MarkerArray ma;
        visualization_msgs::Marker prune_marker;
        prune_marker.header.frame_id = m_parent_frame;
        prune_marker.header.stamp = m_stampLastUpdate;
        prune_marker.type = visualization_msgs::Marker::SPHERE;
        prune_marker.action = visualization_msgs::Marker::DELETEALL;

        ma.markers.push_back(prune_marker);
        m_state_viz_pub.publish(ma);

        ma.markers.clear();
        prune_marker.type = visualization_msgs::Marker::LINE_STRIP;
        ma.markers.push_back(prune_marker);
        m_data_association_viz_pub.publish(ma);
    }
}

void SLAMBASE::compute_ellipse_orientation_scale(
    tf::Quaternion &orientation, Eigen::Vector3d &scale,
    const mrpt::math::CMatrixDouble covariance)
{
    tf::Matrix3x3 tf3d;
    Eigen::Vector3d eigenvalues(Eigen::Vector3d::Identity());
    Eigen::Matrix3d eigenvectors(Eigen::Matrix3d::Zero());

    // compute eigen vectors and eigen values from covariance matrix
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(
#if MRPT_VERSION >= 0x199
        covariance.asEigen()
#else
        covariance
#endif
    );

    if (eigensolver.info() == Eigen::Success)
    {
        eigenvalues = eigensolver.eigenvalues();
        eigenvectors = eigensolver.eigenvectors();
    }
    else
    {
        ROS_ERROR_STREAM("failed to compute eigen vectors/values for position. Is "
                         "the covariance matrix correct?");
        eigenvalues = Eigen::Vector3d::Zero(); // Setting the scale to zero will
                                               // hide it on the screen
        eigenvectors = Eigen::Matrix3d::Identity();
    }

    // Be sure we have a right-handed orientation system
    makeRightHanded(eigenvectors, eigenvalues);

    // Rotation matrix
    tf3d.setValue(eigenvectors(0, 0), eigenvectors(0, 1), eigenvectors(0, 2),
                  eigenvectors(1, 0), eigenvectors(1, 1), eigenvectors(1, 2),
                  eigenvectors(2, 0), eigenvectors(2, 1), eigenvectors(2, 2));

    // get orientation from rotation matrix
    tf3d.getRotation(orientation);
    // get scale
    scale[0] = eigenvalues[0];
    scale[1] = eigenvalues[1];
    scale[2] = eigenvalues[2];
}

template <typename T, typename F>
void SLAMBASE::publish_map_and_association_landmarks(T &landmark_structure, VectorXd &robotpose, 
    std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform,
    const std::vector<std::pair<size_t, double>> &neg_info_indices_dists,
    std::vector<std::pair<int, int>>& current_association)
{

    if (!(m_map_landmark_pub.getNumSubscribers() || 
          m_confidence_count_publisher.getNumSubscribers() || 
          m_association_landmarks_pub.getNumSubscribers() ||
          m_outofframe_landmarks_pub.getNumSubscribers()
          ))
        return;

    nexus_msgs::objectPoints map_landmarks;
    nexus_msgs::objectPoints association_landmarks; // New object for associations
    nexus_msgs::objectPoints outofframe_landmarks;

    map_landmarks.header.frame_id = m_parent_frame;
    association_landmarks.header.frame_id = m_parent_frame; // Same frame for associations
    outofframe_landmarks.header.frame_id = m_parent_frame;
    
    map_landmarks.header.stamp = m_stampCurrentUpdate;
    association_landmarks.header.stamp = m_stampCurrentUpdate; // Same time stamp for associations
    outofframe_landmarks.header.stamp = m_stampCurrentUpdate;
    
    std::vector<std::pair<size_t, double>> indices_dists;
    size_t nMatches;

    if (m_kd_tree)
    {
        landmark_filter_query_kd_tree<T, F>(indices_dists,
                                            landmark_structure,
                                            robotpose);

        nMatches = indices_dists.size();
    }
    else
    {
        nMatches = landmark_structure.size();
    }

    if (m_rviz)
    {

        if (m_negative_information && !p_first_measurement)
        {
            publish_neg_info_camera_area(current_world_to_camera_transform, m_distance_map);
        }

        if (m_kd_tree && !p_first_measurement)
        {
            publish_kd_camera_area(current_world_to_camera_transform, m_distance_map);

            publish_kd_radius(robotpose);
        }
    }

    int i = 0;
    visualization_msgs::MarkerArray ma;
    visualization_msgs::Marker marker;

    if (m_rviz)
    {
        marker.header.frame_id = m_parent_frame;
        marker.header.stamp = m_stampCurrentUpdate;

        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.lifetime = ros::Duration(0);
    }
    
    nexus_msgs::intArray int_arr;
    
    for (size_t w = 0; w < nMatches; w++) {
        
        size_t lm_idx;

        if (m_kd_tree)
        {
            lm_idx = indices_dists[w].first;
        }
        else
        {
            lm_idx = w;
        }
        
        bool process_landmark = true;
        bool process_association = false;
        bool process_inframe = false;
        
        const int reliability_count = landmark_structure.get_landmark_reliability_count(lm_idx);
        if (!(m_confidence_count == 0) && m_negative_information)
        {
            if (reliability_count < m_confidence_count)
            {
                process_landmark = false;
            }
        }

        // Check if lm_idx is in current_association and if so, publish it
        auto it = std::find_if(neg_info_indices_dists.begin(), neg_info_indices_dists.end(),
                                [lm_idx](const std::pair<size_t, double> &assoc) {
                                    return assoc.first == lm_idx;
                                });
        if (it != neg_info_indices_dists.end()) {
            // Add to association_landmarks
            process_inframe = true;
        }

        // Check if lm_idx is in current_association and if so, publish it
        auto it_2 = std::find_if(current_association.begin(), current_association.end(),
                                [lm_idx](const std::pair<int, int> &assoc) {
                                    return assoc.first == lm_idx;
                                });
        if (it_2 != current_association.end()) {
            // Add to association_landmarks
            process_association = true;
        }

        if (process_landmark || process_inframe || process_association)
        {
            double *lmpose = landmark_structure.get_landmark_pose(lm_idx);
            const uint32_t id = landmark_structure.get_landmark_id(lm_idx);
            int16_t classname = landmark_structure.get_landmark_class(lm_idx);
            const double &u = landmark_structure.get_landmark_u_coordinate(lm_idx);
            const double &v = landmark_structure.get_landmark_v_coordinate(lm_idx);

            nexus_msgs::objectPoint landmark;

            landmark.id = id;
            landmark.world.resize(3);
            landmark.world[0] = *(lmpose);
            landmark.world[1] = *(lmpose + 1);
            landmark.world[2] = *(lmpose + 2);

            landmark.class_name = classname;
            landmark.u = u;
            landmark.v = v;

            geometry_msgs::PointStamped in, out;
            in.header.frame_id = m_parent_frame;
            in.header.stamp = m_stampCurrentUpdate;
            in.point.x = *(lmpose);
            in.point.y = *(lmpose + 1);
            in.point.z = *(lmpose + 2);

            try
            {
                m_listener.waitForTransform(m_base_frame, m_parent_frame, m_stampCurrentUpdate, ros::Duration(1.0));
                m_listener.transformPoint(m_base_frame, in, out);
            }
            catch (tf::TransformException)
            {
                ROS_ERROR("viz_and_pub_Landmarks Failed to transform landmark from (%s) to (%s)", m_parent_frame.c_str(), m_base_frame.c_str());
                return;
            }

            landmark.base.resize(3);
            landmark.base[0] = out.point.x;
            landmark.base[1] = out.point.y;
            landmark.base[2] = out.point.z;

            if (p_debug_confidence) int_arr.array.push_back(static_cast<uint16_t>(reliability_count));
            if (process_landmark) map_landmarks.boxes.push_back(landmark);
            if (process_association) association_landmarks.boxes.push_back(landmark);
            if (process_landmark && !process_inframe) outofframe_landmarks.boxes.push_back(landmark);
            if (m_rviz)
            {
                
                Eigen::MatrixXd covariance = landmark_structure.get_landmark_covariance(lm_idx);
                std_msgs::ColorRGBA color;

                Eigen::Vector3d scale;
                tf::Quaternion orientation;
                mrpt::math::CMatrixDouble cov;

                cov.resize(3, 3);
                cov(0, 0) = covariance(0, 0);
                cov(0, 1) = covariance(0, 1);
                cov(0, 2) = covariance(0, 2);

                cov(1, 0) = covariance(1, 0);
                cov(1, 1) = covariance(1, 1);
                cov(1, 2) = covariance(1, 2);

                cov(2, 0) = covariance(2, 0);
                cov(2, 1) = covariance(2, 1);
                cov(2, 2) = covariance(2, 2);

                compute_ellipse_orientation_scale(orientation, scale, cov);

                marker.id = i;

                if (classname == 2)
                {
                    marker.color.a = 1.0;
                    marker.color.r = 1.0;
                    marker.color.g = 0.0;
                    marker.color.b = 0.0;
                }
                else if (classname == 1)
                {
                    marker.color.a = 1.0;
                    marker.color.r = 0.0;
                    marker.color.g = 1.0;
                    marker.color.b = 0.0;
                }

                marker.type = visualization_msgs::Marker::SPHERE;
                marker.pose.position.x = *(lmpose);
                marker.pose.position.y = *(lmpose + 1);
                marker.pose.position.z = *(lmpose + 2);
                marker.pose.orientation.x = orientation.x();
                marker.pose.orientation.y = orientation.y();
                marker.pose.orientation.z = orientation.z();
                marker.pose.orientation.w = orientation.w();

                if (m_inflated_visualization)
                {
                    marker.scale.x = 0.05;
                    marker.scale.y = 0.05;
                    marker.scale.z = 0.05;
                }
                else
                {
                    marker.scale.x = sqrt(scale[0]);
                    marker.scale.y = sqrt(scale[1]);
                    marker.scale.z = sqrt(scale[2]);
                }

                ma.markers.push_back(marker);
                i++;
            }
        }

    }

    if (p_debug_confidence)
    {
        m_confidence_count_publisher.publish(int_arr);
    }

    if (m_rviz)
    {
        m_state_viz_pub.publish(ma);
    }

    m_map_landmark_pub.publish(map_landmarks);

    if (m_association_landmarks_pub.getNumSubscribers()) {
        m_association_landmarks_pub.publish(association_landmarks); // Publish the association landmarks
    }

    if (m_outofframe_landmarks_pub.getNumSubscribers()){
        m_outofframe_landmarks_pub.publish(outofframe_landmarks);
    }
}

void SLAMBASE::body_twist(const Eigen::Matrix4d &T_i_0, const Eigen::Matrix4d &T_i_1, const double &dt, Eigen::Vector3d &lin_vel, Eigen::Vector3d &ang_vel)
{
    Eigen::Matrix4d T_inc = mr::TransInv(T_i_0) * T_i_1;
    Eigen::MatrixXd twist_scew_b = mr::MatrixLog6(T_inc);
    std::vector<Eigen::MatrixXd> R_p = mr::TransToRp(twist_scew_b);
    ang_vel = mr::so3ToVec(R_p[0]) / dt;
    lin_vel = R_p[1] / dt;
}

void SLAMBASE::makeRightHanded(Eigen::Matrix3d &eigenvectors,
                               Eigen::Vector3d &eigenvalues)
{
    // Note that sorting of eigenvalues may end up with left-hand coordinate
    // system. So here we correctly sort it so that it does end up being
    // righ-handed and normalised.
    Eigen::Vector3d c0 = eigenvectors.block<3, 1>(0, 0);
    c0.normalize();
    Eigen::Vector3d c1 = eigenvectors.block<3, 1>(0, 1);
    c1.normalize();
    Eigen::Vector3d c2 = eigenvectors.block<3, 1>(0, 2);
    c2.normalize();
    Eigen::Vector3d cc = c0.cross(c1);
    if (cc.dot(c2) < 0)
    {
        eigenvectors << c1, c0, c2;
        double e = eigenvalues[0];
        eigenvalues[0] = eigenvalues[1];
        eigenvalues[1] = e;
    }
    else
    {
        eigenvectors << c0, c1, c2;
    }
}

template void SLAMBASE::viz_data_association<Landmarks>(const std::vector<std::pair<int, int>> &current_association,
                                                        Landmarks &landmark_structure,
                                                        VectorXd &robot_pose);

template void SLAMBASE::publish_image<Landmarks>(const sensor_msgs::Image &image_msg,
                                                 Landmarks &landmark_structure,
                                                 const std::vector<std::pair<int, int>> &current_association);

template void SLAMBASE::publish_map_and_association_landmarks<Landmarks, my_kd_tree_t>(Landmarks &landmark_structure, VectorXd &robotpose, 
    std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform,
    const std::vector<std::pair<size_t, double>> &neg_info_indices_dists, std::vector<std::pair<int, int>>& current_association);
