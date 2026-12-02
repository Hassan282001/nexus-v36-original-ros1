#include "slam.h"

FastSLAM1::FastSLAM1(ros::NodeHandle &nh, ros::NodeHandle &pnh, bool test_mode) : FastSLAM_BASE(nh, pnh, test_mode)
{
    ROS_INFO("[FastSLAM1]: Constructed!");
}

FastSLAM1::~FastSLAM1()
{
}

void FastSLAM1::setup_reconfigure_params()
{
}

void FastSLAM1::particle_thread(const mrpt::poses::CPose3D &pose_increment, Particle &particle, const nexus_msgs::objectPoints &observations)
{

    auto start = std::chrono::high_resolution_clock::now();

    if (p_debug_prediction)
    {
        std::cout << "[FastSLAM1::particle_thread]: Predicting.." << '\n';
    }

    predict(particle, pose_increment);

    if (m_time_profiling_per_particle)
    {
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        ROS_INFO("[FastSLAM1::particle_thread]: Time for per-Particle Prediction, in ms: %ld", duration.count());
    }

    if (m_kd_tree || m_negative_information)
    {
        ros::Time stamp = ros::Time(0);
        populateCameraWorldTransforms(
            particle.current_camera_to_world_transform,
            particle.current_world_to_camera_transform,
            stamp);
    }
    
    particle.current_association.clear();

    int num_known = 0;

    if (m_allow_known_association_usage)
    {
        for (const auto &i : observations.boxes)
        {
            if (!std::isnan(i.id))
            {
                num_known++;
            }
        }
    }

    bool known_association = false;

    if (m_allow_known_association_usage)
    {
        if (num_known > 0 && num_known < observations.boxes.size())
        {
            ROS_FATAL("[FastSLAM1::particle_thread]: Only some of the observations are known! We do not support this condition. Will proceed with unknown data association assumption");
            known_association = false;
        }
        else if (num_known == 0)
        {
            known_association = false;
        }
        else if (num_known == observations.boxes.size())
        {
            known_association = true;
        }
        else
        {
            throw std::runtime_error("[FastSLAM1::particle_thread]: logic error");
        }
    }

    if (p_debug_association)
    {
        std::cout << "[FastSLAM1::particle_thread]: Associating.." << '\n';
    }

    if (known_association)
    {
        if (p_debug_association)
        {
            std::cout << "[FastSLAM1::particle_thread]: Known Association.." << '\n';
        }

        auto start = std::chrono::high_resolution_clock::now();

        for (int i = 0; i < observations.boxes.size(); i++)
        {
            int index = particle.lms().get_landmark_index_from_id(observations.boxes[i].id);
            particle.current_association.push_back(std::make_pair(index, i));

            if (index != -1)
            {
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
                        particle.lms().get_landmark_by_index(index)->xf(),
                        particle.lms().get_landmark_by_index(index)->Zp());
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
                        particle.lms().get_landmark_by_index(index)->xf(),
                        particle.lms().get_landmark_by_index(index)->Zp());
                }
            }
            
        }

        if (m_time_profiling_per_particle)
        {
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

            ROS_INFO("[FastSLAM1::particle_thread]: Time for per-Particle Association with %ld observations, in ms: %ld", observations.boxes.size(), duration.count());
        }
    }
    else
    {

        if (p_debug_association)
        {
            std::cout << "[FastSLAM1::particle_thread]: UnKnown Association.." << '\n';
        }
        particle.current_association = dataassociation(particle, observations);
    }

    if (p_debug_association)
    {
        std::cout << "[FastSLAM1::particle_thread]: Association" << '\n';
        for (const auto &a : particle.current_association)
        {
            std::cout << a.first << ' ' << a.second << '\n';
        }
    }

    start = std::chrono::high_resolution_clock::now();

    #pragma omp parallel for if (m_parallel_for) default(none) shared(observations)
    for (int a = 0; a < particle.current_association.size(); a++)
    {
        if (particle.current_association[a].first != -1) // old
        {
            VectorXd zf = VectorXd::Zero(3);
            zf << observations.boxes[particle.current_association[a].second].base[0], observations.boxes[particle.current_association[a].second].base[1], observations.boxes[particle.current_association[a].second].base[2];

            Eigen::MatrixXd Q;
            if (m_modulate_variance_from_measurement)
            {
                populate_covariance_from_message(Q, observations.boxes[particle.current_association[a].second].covariance);
            }
            else
            {
                Q = m_Q;
            }

            feature_update(particle,
                           zf,
                           particle.current_association[a].first,
                           Q,
                           observations.boxes[particle.current_association[a].second].class_name,
                           observations.boxes[particle.current_association[a].second].u,
                           observations.boxes[particle.current_association[a].second].v,
                           m_twod_mode);
        }
    }

    if (m_time_profiling_per_particle)
    {
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        ROS_INFO("[FastSLAM1::particle_thread]: Time for per-Particle weight/feature update, in ms: %d", duration.count());
    }

    start = std::chrono::high_resolution_clock::now();
    int num_new = 0;

    // TODO try to parallelize this, and see if it works
    if (known_association)
    {
        for (int i = 0; i < particle.current_association.size(); i++)
        {
            if (particle.current_association[i].first == -1)
            {
                VectorXd zf = VectorXd::Zero(3);
                zf << observations.boxes[particle.current_association[i].second].base[0], observations.boxes[particle.current_association[i].second].base[1], observations.boxes[particle.current_association[i].second].base[2];

                Eigen::MatrixXd Q;
                if (m_modulate_variance_from_measurement)
                {
                    populate_covariance_from_message(Q, observations.boxes[particle.current_association[i].second].covariance);
                }
                else
                {
                    Q = m_Q;
                }

                int new_idx = add_feature(particle, zf, Q, observations.boxes[particle.current_association[i].second].class_name, observations.boxes[particle.current_association[i].second].u, observations.boxes[particle.current_association[i].second].v, known_association, observations.boxes[particle.current_association[i].second].id);
                particle.current_association[i].first = new_idx;
                num_new++;
            }
        }
        if (m_time_profiling_per_particle)
        {
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
            ROS_INFO("[FastSLAM1::particle_thread]: Time for per-Particle feature addition with %d new landmarks, in ms: %ld", num_new, duration.count());
        }
    }
    else
    {
        for (auto &a : particle.current_association)
        {
            if (a.first == -1) // new
            {

                VectorXd zf = VectorXd::Zero(3);
                zf << observations.boxes[a.second].base[0], observations.boxes[a.second].base[1], observations.boxes[a.second].base[2];

                int dummy_id = -1;
                Eigen::MatrixXd Q;
                if (m_modulate_variance_from_measurement)
                {
                    populate_covariance_from_message(Q, observations.boxes[a.second].covariance);
                }
                else
                {
                    Q = m_Q;
                }
                int new_idx = add_feature(particle, zf, Q, observations.boxes[a.second].class_name, observations.boxes[a.second].u, observations.boxes[a.second].v, known_association, dummy_id);
                a.first = new_idx;
                num_new++;
            }
        }

        if (m_time_profiling_per_particle)
        {
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
            ROS_INFO("[FastSLAM1::particle_thread]: Time for per-Particle feature addition with %d new landmarks, in ms: %ld", num_new, duration.count());
        }
    }

    start = std::chrono::high_resolution_clock::now();

    if (m_negative_information && !p_first_measurement)
    {
        if (p_debug_association)
        {
            std::cout << "[FastSLAM1::particle_thread]: before negative information.." << '\n';
            particle.lms().print_list();
        }
        negative_information(particle);
        if (m_time_profiling_per_particle)
        {
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
            ROS_INFO("[FastSLAM1::particle_thread]: Time for per-Particle negative information, in ms: %ld", duration.count());
        }

        if (p_debug_association)
        {
            std::cout << "[FastSLAM1::particle_thread]: after negative information" << '\n';
            particle.lms().print_list();
        }
    }
}

void FastSLAM1::no_measurement_particle_thread(const mrpt::poses::CPose3D &pose_increment, Particle &particle)
{

    predict(particle, pose_increment);
    particle.current_association.clear();

    if (m_kd_tree || m_negative_information)
    {
        ros::Time stamp = ros::Time(0);
        populateCameraWorldTransforms(
            particle.current_camera_to_world_transform,
            particle.current_world_to_camera_transform,
            stamp);    
    }

    if (m_negative_information && !p_first_measurement)
    {
        negative_information(particle);
    }
}

void FastSLAM1::run(nexus_msgs::objectPoints &observations, const nav_msgs::Odometry &odom_msg)
{

    if (observations.header.stamp == m_stampLastUpdate)
    {
        ROS_WARN("[FastSLAM1::run]: receiving old stamped observations");
        return;
    }

    if (!initialized)
    {
        ROS_INFO("[FastSLAM1::run]: updating initialization");
        update_initialization(odom_msg);
        return;
    }

    if (m_prune_mutex.try_lock())
    {

        m_stampCurrentUpdate = observations.header.stamp;

        if ((m_negative_information || m_kd_tree) && observations.boxes.size())
        {
            double max_depth;
            if (get_max_depth(observations, max_depth))
            {
                update_camera_info(max_depth);
            }
            else
            {
                return;
            }
        }

        if (m_modulate_variance_from_measurement)
        {
            updateMeasurementCovariances(observations);
        }

        if (p_debug_association || p_debug_prediction || p_debug_covariance)
        {
            ROS_INFO("[FastSLAM1::run]: Measurement Size %ld", observations.boxes.size());
        }

        mrpt::poses::CPose3D pose_increment;

        get_pose_increment(m_last_transform, odom_msg, pose_increment);
        m_last_transform = odom_msg;

        if (!observations.boxes.size())
        {

            std::vector<std::thread> threads;

            auto start = std::chrono::high_resolution_clock::now();

            no_measurement_particle_thread(pose_increment, m_particle);

            if (m_time_profiling)
            {
                auto end = std::chrono::high_resolution_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

                ROS_INFO("[FastSLAM1::run]: Time for No Measurement Particle Updates in ms: %d", duration.count());
            }

            start = std::chrono::high_resolution_clock::now();

            publish_information();

            if (m_time_profiling)
            {
                auto end = std::chrono::high_resolution_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
                ROS_INFO("[FastSLAM1::run]: Time for Information Publishing: %ld", duration.count());
            }

            p_first_iteration = false;
            m_stampLastUpdate = m_stampCurrentUpdate;

            if (m_image_mode)
            {

                auto start = std::chrono::high_resolution_clock::now();
                publish_image<Landmarks>(image, m_particle.lms(), m_particle.current_association);

                auto end = std::chrono::high_resolution_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

                if (m_time_profiling)
                {
                    auto end = std::chrono::high_resolution_clock::now();
                    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
                    ROS_INFO("[FastSLAM1::run]: Time for Image Publishing, in ms: %d", duration.count());
                    std::cout << '\n';
                }
            }

            m_prune_mutex.unlock();
            return;
        }

        auto start = std::chrono::high_resolution_clock::now();

        particle_thread(pose_increment, m_particle, observations);

        if (m_time_profiling)
        {

            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

            ROS_INFO("[FastSLAM1::run]: Time for Particles Update with %d measurements, in ms: %d", observations.boxes.size(), duration.count());
            nexus_slam::slam_time_profile msg;
            msg.num_measurements = observations.boxes.size();
            msg.num_milliseconds = duration.count();
            msg.num_landmarks = m_particle.lms().size();
            m_time_profile_pub.publish(msg);
        }

        start = std::chrono::high_resolution_clock::now();

        publish_information();
        if (m_time_profiling)
        {
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
            ROS_INFO("[FastSLAM1::run]: Time for Information Publishing: %ld", duration.count());
        }

        if (m_image_mode)
        {

            auto start = std::chrono::high_resolution_clock::now();
            publish_image<Landmarks>(image, m_particle.lms(), m_particle.current_association);

            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

            if (m_time_profiling)
            {
                auto end = std::chrono::high_resolution_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
                ROS_INFO("[FastSLAM1::run]: Time for Image Publishing, in ms: %d", duration.count());
                std::cout << '\n';
            }
        }

        p_first_measurement = false;
        p_first_iteration = false;
        m_stampLastUpdate = m_stampCurrentUpdate;
        m_prune_mutex.unlock();
    }
    else
    {
        ROS_WARN("[FastSLAM1::run]: Failed to obtain lock in slam callback");
    }
}

void FastSLAM1::predict(Particle &particle, const mrpt::poses::CPose3D &pose_increment)
{
    update_particle_position(particle, pose_increment);
}

bool FastSLAM1::update_particle_position(Particle &particle, const mrpt::poses::CPose3D &pose_increment)
{

    if (m_twod_mode)
    {

        sample_pose_2d(particle, pose_increment);
        if (std::isnan(particle.xv()(0)))
        {
            throw std::runtime_error("particle pose is nan after sampling");
        }
        if (p_debug_prediction)
        {
            std::cout << "[FastSLAM1::update_particle_position][DEBUG]: particle pose after sampling (x,y,q_x,q_y,q_z,q_r) " << particle.xv()(0) << ' ' << particle.xv()(1) << ' ' << particle.getqX() << ' ' << particle.getqY() << ' ' << particle.getqZ() << ' ' << particle.getqR() << '\n';
        }
    }
    else
    {

        if (p_debug_prediction)
        {
            std::cout << "[FastSLAM1::update_particle_position][DEBUG]: particle pose before sampling " << particle.xv()(0) << ' ' << particle.xv()(1) << ' ' << particle.xv()(2) << ' ' << particle.xv()(3) << ' ' << particle.xv()(4) << ' ' << particle.xv()(5) << ' ' << '\n';
            std::cout << "[FastSLAM1::update_particle_position][DEBUG]: pose_increment" << '\n';
            std::cout << "[FastSLAM1::update_particle_position][DEBUG]: " << pose_increment << '\n';
        }

        sample_pose(particle, pose_increment);
        if (p_debug_prediction)
        {
            std::cout << "[FastSLAM1::update_particle_position][DEBUG]: particle pose after sampling " << particle.xv()(0) << ' ' << particle.xv()(1) << ' ' << particle.xv()(2) << ' ' << particle.xv()(3) << ' ' << particle.xv()(4) << ' ' << particle.xv()(5) << ' ' << '\n';
        }

        if (std::isnan(particle.xv()(0)))
        {
            throw std::runtime_error("particle pose is nan after sampling");
        }
    }

    if (m_twod_mode)
    {
        measurement_jacobian_wrt_landmark(particle.Hf(), 0, 0, particle.xv()(2));
    }
    else
    {
        measurement_jacobian_wrt_landmark(particle.Hf(), particle.xv()(3), particle.xv()(4), particle.xv()(5));
    }

    return true;
}

void FastSLAM1::print_state()
{

    std::cout << "Pose" << '\n';
    std::cout << m_particle.xv() << '\n';
    std::cout << '\n';

    std::cout << "lms" << '\n';
    for (int i = 0; i < m_particle.lms().size(); i++)
    {
        LandMark *lm = m_particle.lms().get_landmark_by_index(i);
        std::cout << "id: " << lm->id << '\n';
        std::cout << "pose: " << lm->xf() << '\n';
        std::cout << "cov: " << lm->Pf() << '\n';
        std::cout << "predicted: " << lm->Zp() << '\n';
        std::cout << "reliability_count " << lm->reliability_count << '\n';
        std::cout << '\n';
    }
}
