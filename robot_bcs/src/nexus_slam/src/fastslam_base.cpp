#include "slam.h"

FastSLAM_BASE::FastSLAM_BASE(ros::NodeHandle &nh, ros::NodeHandle &pnh, bool test_mode) : SLAMBASE(nh, pnh, test_mode)
{
    get_params();

    m_poses_pub = m_nh.advertise<geometry_msgs::PoseArray>("particle_poses_topic", 1);
    if (p_debug_confidence)
        m_confidence_count_publisher = m_nh.advertise<nexus_msgs::intArray>("confidence_count_array", 1);
    if (m_time_profiling)
        m_time_profile_pub = m_nh.advertise<nexus_slam::slam_time_profile>("time_profile", 1);
}

FastSLAM_BASE::~FastSLAM_BASE()
{
    m_prune_thread_boolean = false;
    if (m_prune_thread.joinable())
    {
        m_prune_thread.join();
    }
}

bool FastSLAM_BASE::initialize()
{

    m_particle = Particle(m_twod_mode);

    ROS_INFO("[FastSLAM_BASE]: Using KD %d Using Neg Info %d", m_kd_tree, m_negative_information);

    m_service_resetPF = m_nh.advertiseService("reset_particle_filter_topic", &FastSLAM_BASE::resetParticleFilter, this);

    if (!m_test_mode)
    {
        m_prune_thread_boolean = true;
        m_prune_thread = std::thread(&FastSLAM_BASE::remove_thread, this);
    }

    ROS_INFO("[FastSLAM_BASE]: Initialized!");
    return true;
}

bool FastSLAM_BASE::resetParticleFilter(nexus_action_service_definition::purge::Request &rqt, nexus_action_service_definition::purge::Response &resp)
{
    ROS_INFO("[FastSLAM_BASE]: Resetting Particle Filter..");
    std::lock_guard<std::mutex> scoped_lock(m_prune_mutex);
    m_stampCurrentUpdate = ros::Time(0);
    m_stampLastUpdate = ros::Time(0);

    p_first_measurement = true;
    p_first_iteration = true;

    initialized = false;

    m_particle = Particle(m_twod_mode);

    ROS_INFO("[FastSLAM_BASE]: Resetted Particle Filter!");
    return true;
}

void FastSLAM_BASE::update_initialization(const nav_msgs::Odometry &odom)
{
    double x, y, z;
    x = odom.pose.pose.position.x;
    y = odom.pose.pose.position.y;
    z = odom.pose.pose.position.z;

    double roll, pitch, yaw;
    tf::Quaternion q = tf::Quaternion(
        odom.pose.pose.orientation.x,
        odom.pose.pose.orientation.y,
        odom.pose.pose.orientation.z,
        odom.pose.pose.orientation.w);
    tf::Matrix3x3 m = tf::Matrix3x3(q);
    m.getRPY(roll, pitch, yaw);

    if (m_twod_mode)
    {

        VectorXd pose(3);
        pose << x, y, yaw;
        m_particle.setXv(pose);
    }
    else
    {

        VectorXd pose(6);
        pose << x, y, z, roll, pitch, yaw;
        m_particle.setXv(pose);
    }

    m_last_transform = odom;
    initialized = true;

    return;
}

void FastSLAM_BASE::get_params()
{
    m_pnh.param<double>("ess_threshold", m_ess_threshold, 0.9);
    m_pnh.param<bool>("collect_stat", m_collect_stat, false);
    m_pnh.param<bool>("publish_poses", m_publish_poses, true);

    m_pnh.param<bool>("debug_prediction", p_debug_prediction, false);
    m_pnh.param<bool>("debug_initialization", p_debug_initialization, false);
    m_pnh.param<bool>("debug_covariance", p_debug_covariance, false);
    m_pnh.param<bool>("debug_confidence", p_debug_confidence, false);

    p_ddr.reset(new ddynamic_reconfigure::DDynamicReconfigure(m_pnh));
    setupDdreconfigureParams();
}

void FastSLAM_BASE::setupDdreconfigureParams()
{

    p_ddr->registerVariable<bool>("negative_information", m_negative_information, boost::bind(&FastSLAM_BASE::negativeInformationCb, this, _1), "negative_information");

    // the lower this is, the more restrictive the filter is
    p_ddr->registerVariable<double>("chi2quantile", m_chi2quantile, boost::bind(&FastSLAM_BASE::chi2QuantileCb, this, _1), "chi2quantile", 0.02, 0.99);

    // the lower this is, the less resampling occures
    p_ddr->registerVariable<double>("ess_threshold", m_ess_threshold, boost::bind(&FastSLAM_BASE::essThresholdCb, this, _1), "ess_threshold", 0.1, 0.99);
    p_ddr->publishServicesTopics();
}
// first is landmark, second is observation
std::vector<std::pair<int, int>> FastSLAM_BASE::dataassociation(Particle &particle, const nexus_msgs::objectPoints &observations)
{
    std::vector<std::pair<int, int>> data_association;

    size_t nMatches;
    std::vector<std::pair<size_t, double>> indices_dists;

    bool querySucceeded = false;

    if (!p_first_measurement)
    {
        if (m_kd_tree)
        {
            if (p_debug_association)
            {
                std::cout << "Current List" << '\n';
                std::cout << "Size: " << particle.lms().size() << '\n';
                particle.lms().print_list();
            }
            ros::Time stamp = ros::Time(0);
            querySucceeded = query_kd_tree<Landmarks, my_kd_max_tree_t>(indices_dists, particle.current_camera_to_world_transform, m_kd_box, particle.lms());

            if (querySucceeded)
                nMatches = indices_dists.size();
            else
                nMatches = particle.lms().size();
        }
        else
        {
            nMatches = particle.lms().size();
        }
    }
    else
    {
        nMatches = particle.lms().size();
    }

    if (p_debug_association)
    {
        std::cout << "nMatches " << nMatches << '\n';
    }

    if (p_debug_association)
    {
        std::cout << "observations " << '\n';
        for (const auto &i : observations.boxes)
        {
            std::cout << i.base[0] << ' ' << i.base[1] << ' ' << i.base[2] << '\n';
        }
    }

    size_t O_length = 3;
    size_t num_measurements = observations.boxes.size();

    mrpt::math::CMatrixDouble Y_predictions_cov_full(O_length * nMatches, O_length * num_measurements);

    #pragma omp parallel for if (m_parallel_for) default(none) copyin(querySucceeded, m_kd_tree, p_first_measurement, m_Q, O_length) shared(particle, indices_dists, Y_predictions_cov_full)
    for (size_t w = 0; w < nMatches; w++)
    {

        size_t lm_idx;

        if (!p_first_measurement)
        {
            if (m_kd_tree && querySucceeded)
            {
                lm_idx = indices_dists[w].first; // This is the index of the prediction
            }
            else
            {
                lm_idx = w;
            }
        }
        else
        {
            lm_idx = w;
        }

        if (m_twod_mode)
        {
            compute_predicted_measurement_for_landmark(
                particle.xv()(0),
                particle.xv()(1),
                0,
                particle.getqX(),
                particle.getqY(),
                particle.getqZ(),
                particle.getqR(),
                particle.lms().get_landmark_by_index(lm_idx)->xf(),
                particle.lms().get_landmark_by_index(lm_idx)->Zp());
        }
        else
        {
            compute_predicted_measurement_for_landmark(
                particle.xv()(0),
                particle.xv()(1),
                particle.xv()(2),
                particle.getqX(),
                particle.getqY(),
                particle.getqZ(),
                particle.getqR(),
                particle.lms().get_landmark_by_index(lm_idx)->xf(),
                particle.lms().get_landmark_by_index(lm_idx)->Zp());
        }

        MatrixXd Sf = particle.Hf() * particle.lms().get_landmark_by_index(lm_idx)->Pf() * particle.Hf().transpose();
        particle.lms().get_landmark_by_index(lm_idx)->setSf(Sf);

        for (size_t i = 0; i < num_measurements; i++)
        {
            MatrixXd Sf_i = particle.lms().get_landmark_by_index(lm_idx)->Sf();
            if (m_modulate_variance_from_measurement)
            {
                Eigen::MatrixXd Q;
                populate_covariance_from_message(Q, observations.boxes[i].covariance);
                Sf_i += Q;
            }
            else
            {
                Sf_i += m_Q;
            }

            Y_predictions_cov_full.insertMatrix(w * O_length, i * O_length, Sf_i);
        }
    }

    if (nMatches == 0)
    {

        for (size_t i = 0; i < num_measurements; i++)
        {
            data_association.push_back(std::make_pair(-1, i));
        }

        return data_association;
    }

    mrpt::slam::TDataAssociationResults results;
    mrpt::slam::TDataAssociationMethod method;

    if (m_data_association_method == "JCBB")
        method = mrpt::slam::TDataAssociationMethod::assocJCBB;
    else if (m_data_association_method == "SCNN")
        method = mrpt::slam::TDataAssociationMethod::assocNN;

    mrpt::slam::data_association_independent_predictions(observations, particle.lms(),
                                                         Y_predictions_cov_full, results, method, m_chi2quantile, m_kd_tree && querySucceeded, indices_dists);

    std::vector<int> v(num_measurements);     // vector with observations.size() ints.
    std::iota(std::begin(v), std::end(v), 0); // Fill with 0, 1, observations.size()-1.
    std::vector<int>::iterator it;

    std::vector<int> association_observations;

    for (std::map<mrpt::slam::observation_index_t, mrpt::slam::prediction_index_t>::const_iterator it = results.associations.begin();
         it != results.associations.end(); ++it)
    {
        size_t lm_idx;

        if (m_kd_tree && querySucceeded)
        {
            lm_idx = indices_dists[it->second].first; // This is the index of the prediction
        }
        else
        {
            lm_idx = it->second;
        }

        data_association.push_back(std::make_pair(lm_idx, it->first));
        association_observations.push_back(it->first);
    }

    for (it = v.begin(); it != v.end(); it++)
    {
        if (std::find(association_observations.begin(), association_observations.end(), (*it)) == association_observations.end())
        {
            data_association.push_back(std::make_pair(-1, (*it)));
        }
    }
    return data_association;
}

int FastSLAM_BASE::add_feature(Particle &particle, const VectorXd &zf, const MatrixXd &R, int16_t class_name, const double &u, const double &v, bool known_association, const int known_id)
{
    double dx, dy, dz;

    dx = zf(0);
    dy = zf(1);
    dz = zf(2);

    double gx, gy, gz;
    double x, y, z;

    if (m_twod_mode)
    {
        x = particle.xv()(0);
        y = particle.xv()(1);
        z = 0;
    }
    else
    {
        x = particle.xv()(0);
        y = particle.xv()(1);
        z = particle.xv()(2);
    }
    transform_to_global(dx,
                        dy,
                        dz,
                        x,
                        y,
                        z,
                        particle.getqX(),
                        particle.getqY(),
                        particle.getqZ(),
                        particle.getqR(),
                        gx, gy, gz);

    LandMark new_lm;
    VectorXd pose(3);
    pose << gx, gy, gz;
    new_lm.setXf(pose);

    if (p_first_measurement)
        new_lm.reliability_count = 1;
    else
        new_lm.reliability_count = 0;

    Eigen::MatrixXd Hiv = particle.Hf().inverse();
    Eigen::MatrixXd pf = Hiv * R * Hiv.transpose();
    new_lm.setPf(pf);
    new_lm.u = u;
    new_lm.v = v;

    new_lm.class_name = class_name;
    if (known_association)
    {
        int id = particle.lms().insert_known_id(new_lm, known_id);
        return id;
    }
    else
    {
        int id = particle.lms().insert(new_lm);
        return id;
    }
}

void FastSLAM_BASE::sample_pose_2d(Particle &particle, const mrpt::poses::CPose3D &pose_increment)
{

    mrpt::poses::CPose2D current(particle.xv()(0), particle.xv()(1), particle.xv()(2));
    mrpt::poses::CPose2D next;

    double roll, pitch, yaw;
    pose_increment.getYawPitchRoll(yaw, pitch, roll);

    mrpt::poses::CPose2D increment(pose_increment.x(), pose_increment.y(), yaw);

    next.composeFrom(current, increment);

    VectorXd v = VectorXd::Zero(3);
    v << next.x(), next.y(), pi_to_pi(next.phi());
    particle.setXv(v);
}

void FastSLAM_BASE::sample_pose(Particle &particle, const mrpt::poses::CPose3D &pose_increment)
{

    mrpt::poses::CPose3D current(particle.xv()(0), particle.xv()(1), particle.xv()(2), particle.xv()(5), particle.xv()(4), particle.xv()(3));
    mrpt::poses::CPose3D next;

    next.composeFrom(current, pose_increment);

    double roll, pitch, yaw;
    next.getYawPitchRoll(yaw, pitch, roll);
    VectorXd v = VectorXd::Zero(6);
    v << next.x(), next.y(), next.z(), pi_to_pi(roll), pi_to_pi(pitch), pi_to_pi(yaw);
    particle.setXv(v);
}

void FastSLAM_BASE::publish_information()
{

    delete_rviz_landmarks();

    if (m_rviz && (m_data_association_viz_pub.getNumSubscribers() > 0))
    {
        viz_data_association<Landmarks>(m_particle.current_association,
                                        m_particle.lms(),
                                        m_particle.xv());
    }

    if (m_publish_poses && m_rviz)
    {
        // TODO can we scale markers based on weights?
        publish_poses();
    }

    mrpt::poses::CPose3D averge_pose;

    if (m_twod_mode)
    {
        averge_pose = mrpt::poses::CPose3D(m_particle.xv()(0), m_particle.xv()(1), 0, m_particle.xv()(2), 0, 0);
    }
    else
    {
        averge_pose = mrpt::poses::CPose3D(m_particle.xv()(0), m_particle.xv()(1), m_particle.xv()(2), m_particle.xv()(5), m_particle.xv()(4), m_particle.xv()(3));
    }

    publish_landmarks(m_particle, averge_pose);
}

void FastSLAM_BASE::publish_poses()
{

    if (!m_poses_pub.getNumSubscribers())
        return;
    geometry_msgs::PoseArray poses;
    poses.poses.resize(1);

    poses.poses[0].position.x = m_particle.xv()(0);
    poses.poses[0].position.y = m_particle.xv()(1);
    if (!m_twod_mode)
        poses.poses[0].position.z = m_particle.xv()(2);

    poses.poses[0].orientation.x = m_particle.getqX();
    poses.poses[0].orientation.y = m_particle.getqY();
    poses.poses[0].orientation.z = m_particle.getqZ();
    poses.poses[0].orientation.w = m_particle.getqR();

    poses.header.frame_id = m_parent_frame;
    poses.header.stamp = m_stampCurrentUpdate;
    m_poses_pub.publish(poses);
}

void FastSLAM_BASE::remove_thread()
{
    ros::Rate r(1.0 / 45.0);
    while (ros::ok() && m_prune_thread_boolean)
    {
        r.sleep();
        if (initialized)
            prune_landmarks();
    }
}

void FastSLAM_BASE::prune_landmarks()
{

    {
        std::lock_guard<std::mutex> scoped_lock(m_prune_mutex);

        std::vector<std::pair<size_t, double>> indices_dists;
        size_t nMatches;

        landmark_filter_query_kd_tree<Landmarks, my_kd_tree_t>(indices_dists,
                                                               m_particle.lms(),
                                                               m_particle.xv());

        nMatches = indices_dists.size();

        std::vector<int> leave_unpruned;
        for (int j = 0; j < nMatches; j++)
        {
            leave_unpruned.push_back(indices_dists[j].first);
        }

        std::vector<int> all(m_particle.lms().size());
        std::iota(std::begin(all), std::end(all), 0);
        std::reverse(all.begin(), all.end());

        for (int j = 0; j < all.size(); j++)
        {
            if (std::find(leave_unpruned.begin(), leave_unpruned.end(), all[j]) == leave_unpruned.end())
            {
                m_particle.lms().remove_lm_idx(all[j]);
            }
        }
    }
}

template <typename T>
std::string to_string_with_precision(const T a_value, const int n = 10)
{
    std::ostringstream out;
    out.precision(n);
    out << std::fixed << a_value;
    return out.str();
}
