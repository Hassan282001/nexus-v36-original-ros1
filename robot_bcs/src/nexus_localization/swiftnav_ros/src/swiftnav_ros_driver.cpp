#include "swiftnav_ros/swiftnav_ros_driver.h"
#include <libsbp/system.h>
#include <libsbp/navigation.h>

#include <iomanip>

#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/NavSatStatus.h>
#include <sensor_msgs/TimeReference.h>
#include <std_msgs/String.h>
#include <ros/time.h>
#include <tf/tf.h>

namespace swiftnav_ros
{
    PIKSI::PIKSI(const ros::NodeHandle &_nh,
                 const ros::NodeHandle &_nh_priv,
                 const std::string _port,
                 bool transform) : nh(_nh),
                                   nh_priv(_nh_priv),
                                   port(_port),
                                   transform(transform),
                                   frame_id("base_link"),
                                   piksid(-1),

                                   heartbeat_diag(nh, nh_priv, "ppiksi_time_diag"),
                                   llh_diag(nh, nh_priv, "ppiksi_llh_diag"),
                                   rtk_diag(nh, nh_priv, "ppiksi_rtk_diag"),

                                   min_llh_rate(0.5),
                                   max_llh_rate(50.0),
                                   min_rtk_rate(0.5),
                                   max_rtk_rate(50.0),
                                   min_heartbeat_rate(0.5),
                                   max_heartbeat_rate(50.0),

                                   llh_pub_freq(diagnostic_updater::FrequencyStatusParam(
                                       &min_llh_rate, &max_llh_rate, 0.1, 50)),
                                   rtk_pub_freq(diagnostic_updater::FrequencyStatusParam(
                                       &min_rtk_rate, &max_rtk_rate, 0.1, 50)),
                                   heartbeat_pub_freq(diagnostic_updater::FrequencyStatusParam(
                                       &min_rtk_rate, &max_rtk_rate, 0.1, 50)),

                                   io_failure_count(0),
                                   last_io_failure_count(0),
                                   open_failure_count(0),
                                   last_open_failure_count(0),
                                   heartbeat_flags(0),

                                   num_llh_satellites(0),
                                   llh_status(0),
                                   llh_lat(0.0),
                                   llh_lon(0.0),
                                   llh_height(0.0),
                                   llh_h_accuracy(0.0),
                                   hdop(1.0),

                                   rtk_status(0),
                                   num_rtk_satellites(0),
                                   rtk_north(0.0),
                                   rtk_east(0.0),
                                   rtk_height(0.0),
                                   rtk_h_accuracy(0.04), // 4cm

                                   spin_rate(2000), // call sbp_process thParamis fast to avoid dropped msgs
                                   spin_thread(&PIKSI::spin, this),

                                   rtk_publish_period(0.2),
                                   last_publish(ros::Time::now())

    {
        cmd_lock.unlock();
        /*
        heartbeat_diag.setHardwareID( "piksi heartbeat" );
        heartbeat_diag.add( heartbeat_pub_freq );

        llh_diag.setHardwareID( "piksi lat/lon" );
        llh_diag.add( llh_pub_freq );

        rtk_diag.setHardwareID( "piksi rtk" );
        rtk_diag.add( "Piksi Status", this, &PIKSI::DiagCB );
        rtk_diag.add( rtk_pub_freq );
        */
        nh_priv.param("frame_id", frame_id, (std::string) "base_link");
        nh_priv.param("disable_pause_gps", m_disable_pause, false);
    }

    PIKSI::~PIKSI()
    {
        spin_thread.interrupt();
        PIKSIClose();
    }

    bool PIKSI::PIKSIOpen()
    {
        boost::mutex::scoped_lock lock(cmd_lock);
        return PIKSIOpenNoLock();
    }

    bool PIKSI::PIKSIOpenNoLock()
    {
        if (piksid >= 0)
            return true;

        piksid = piksi_open(port.c_str(), 115200);

        if (piksid < 0)
        {
            open_failure_count++;
            return false;
        }

        sbp_state_init(&state);
        sbp_state_set_io_context(&state, &piksid);

        //   sbp_register_callback(&state, SBP_MSG_HEARTBEAT, &heartbeat_callback, (void*) this, &heartbeat_callback_node);
        sbp_register_callback(&state, SBP_MSG_GPS_TIME, &time_callback, (void *)this, &time_callback_node);
        sbp_register_callback(&state, SBP_MSG_POS_LLH, &pos_llh_callback, (void *)this, &pos_llh_callback_node);
        //		sbp_register_callback(&state, SBP_BASELINE_ECEF, &baseline_ecefCallback, (void*) this, &baseline_ecef_callback_node);
        sbp_register_callback(&state, SBP_MSG_BASELINE_NED, &baseline_ned_callback, (void *)this, &baseline_ned_callback_node);
        //		sbp_register_callback(&state, SBP_VEL_ECEF, &vel_ecefCallback, (void*) this, &vel_ecef_callback_node);
        // sbp_register_callback(&state, SBP_MSG_VEL_NED, &vel_ned_callback, (void*) this, &vel_ned_callback_node);

        sbp_register_callback(&state, SBP_MSG_POS_LLH_COV, &pos_llh_cov_callback, (void *)this, &pos_llh_cov_callback_node);

        // IMU
        // sbp_register_callback(&state, SBP_MSG_IMU_RAW, &imu_raw_callback, (void*) this, &imu_raw_callback_node);
        // sbp_register_callback(&state, SBP_MSG_IMU_AUX, &imu_aux_callback, (void*) this, &imu_aux_callback_node);

        m_pause_robot_client = std::make_shared<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>>("pause_robot_interface_gps", true);

        llh_pub = nh.advertise<sensor_msgs::NavSatFix>("gps/fix", 1);
        rtk_pub = nh.advertise<nav_msgs::Odometry>("gps/rtkfix", 1);
        cov_pub = nh.advertise<nav_msgs::Odometry>("gps/cov", 1);
        // imu_pub = nh.advertise<sensor_msgs::Imu>( "gps/imu", 1);

        time_pub = nh.advertise<sensor_msgs::TimeReference>("gps/time", 1);

        return true;
    }

    void PIKSI::PIKSIClose()
    {
        boost::mutex::scoped_lock lock(cmd_lock);
        PIKSICloseNoLock();
    }

    void PIKSI::PIKSICloseNoLock()
    {
        int8_t old_piksid = piksid;
        if (piksid < 0)
        {
            return;
        }
        piksid = -1;
        piksi_close(old_piksid);
        if (llh_pub)
            llh_pub.shutdown();
        if (time_pub)
            time_pub.shutdown();
    }

    void imu_raw_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {
        msg_imu_raw_t imu = *(msg_imu_raw_t *)msg;

        // sensor_msgs::Imu* imu_msg = new sensor_msgs::Imu;
        sensor_msgs::Imu imu_msg;

        class PIKSI *driver = (class PIKSI *)context;

        if (driver->imu_handler.convertSbpToRos(imu, len, imu_msg))
        {
            driver->imu_pub.publish(imu_msg);
        }
    }

    void imu_aux_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {
        msg_imu_aux_t imu_aux = *(msg_imu_aux_t *)msg;

        class PIKSI *driver = (class PIKSI *)context;

        driver->imu_handler.callbackToImuAux(imu_aux, len);
    }

    void heartbeat_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {
        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver heartbeat context void." << '\n';
            return;
        }

        msg_heartbeat_t hb = *(msg_heartbeat_t *)msg;

        class PIKSI *driver = (class PIKSI *)context;
        driver->heartbeat_pub_freq.tick();
        driver->heartbeat_flags |= (hb.flags & 0x7); // accumulate errors for diags
        driver->sbp_protocol_version = (hb.flags & 0xFF0000) >> 16;
        if (driver->sbp_protocol_version < 2)
        {
            std::cerr << "SBP Major protocol version mismatch. "
                         "Driver compatible with 2.0 and later. Version "
                      << driver->sbp_protocol_version << driver->heartbeat_flags << " detected." << '\n';
            return;
        }
    }

    void time_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {

        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver time context void." << '\n';
            return;
        }

        class PIKSI *driver = (class PIKSI *)context;

        msg_gps_time_t time = *(msg_gps_time_t *)msg;

        // std::cout << driver->port << " time cb: " << time.tow << ' ' << time.wn << '\n';

        if ((time.flags & 0x7) != 0)
        {

            sensor_msgs::TimeReference time_msg;

            time_msg.header.frame_id = driver->frame_id;
            time_msg.header.stamp = ros::Time::now();

            time_msg.time_ref.sec = time.tow;
            time_msg.source = "gps";

            driver->time_pub.publish(time_msg);
        }

        return;
    }

    void pos_llh_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {
        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver pos_llh context void." << '\n';
            return;
        }

        class PIKSI *driver = (class PIKSI *)context;

        msg_pos_llh_t llh = *(msg_pos_llh_t *)msg;

        // populate diagnostic data
        driver->llh_pub_freq.tick();
        driver->llh_status |= llh.flags;

        position_status_index = (llh.flags & 0x7);

        if ((llh.flags & 0x7) != 0)
        {

            sensor_msgs::NavSatFix llh_msg;

            llh_msg.header.frame_id = driver->frame_id;
            llh_msg.header.stamp = ros::Time::now();

            llh_msg.status.status = 0;
            llh_msg.status.service = 1;

            llh_msg.latitude = llh.lat;
            llh_msg.longitude = llh.lon;
            llh_msg.altitude = llh.height;

            // populate the covariance matrix
            double h_covariance = pow(llh.h_accuracy * 1e-3, 2); // Convert mm to m and take the ^2 for going from std to cov
            double v_covariance = pow(llh.v_accuracy * 1e-3, 2); // Convert mm to m and take the ^2 for going from std to cov
            llh_msg.position_covariance[0] = h_covariance;       // x = 0, 0
            llh_msg.position_covariance[4] = h_covariance;       // y = 1, 1
            llh_msg.position_covariance[8] = v_covariance;       // z = 2, 2

            driver->llh_pub.publish(llh_msg);

            driver->num_llh_satellites = llh.n_sats;
            driver->llh_lat = llh.lat;
            driver->llh_lon = llh.lon;
            driver->llh_height = llh.height;
            driver->llh_h_accuracy = llh.h_accuracy / 1000.0;
            driver->llh_v_accuracy = llh.v_accuracy / 1000.0;
        }

        return;
    }

    void baseline_ned_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {

        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver baseline context void." << '\n';
            return;
        }

        class PIKSI *driver = (class PIKSI *)context;

        msg_baseline_ned_t sbp_ned = *(msg_baseline_ned_t *)msg;

        // save diagnostic data
        driver->rtk_pub_freq.tick();
        driver->rtk_status = sbp_ned.flags;

        rtk_status_index = (sbp_ned.flags & 0x7);

        if (((sbp_ned.flags & 0x4) == 0))
        { // used to be 0x7 which meant that float fix was included.  https://github.com/swift-nav/libsbp/blob/master/docs/sbp.pdf
            ROS_WARN_THROTTLE(1, "Do not have RTK FIX on Position GPS");
            if (!driver->m_paused)
            {
                if (driver->m_pause_robot_client->isServerConnected() && !(driver->m_disable_pause))
                {
                    nexus_pause_control::PauseGoal goal;
                    goal.pause = true;
                    driver->m_pause_robot_client->sendGoalAndWait(goal);
                    driver->m_paused = true;
                }
            }
        }
        else
        {

            if (driver->m_paused)
            {
                if (driver->m_pause_robot_client->isServerConnected() && !(driver->m_disable_pause))
                {
                    nexus_pause_control::PauseGoal goal;
                    goal.pause = false;
                    driver->m_pause_robot_client->sendGoalAndWait(goal);
                    driver->m_paused = false;
                }
            }
            nav_msgs::Odometry rtk_odom_msg; //( new nav_msgs::Odometry );

            geometry_msgs::PoseStamped gps_pose;
            geometry_msgs::Vector3Stamped gps_velocity;

            geometry_msgs::Point pt;
            geometry_msgs::Quaternion quat;

            quat.x = 0;
            quat.y = 0;
            quat.z = 0;
            quat.w = 1;

            pt.x = sbp_ned.e / 1000.0;
            pt.y = sbp_ned.n / 1000.0;
            pt.z = -sbp_ned.d / 1000.0;

            gps_velocity.vector.x = driver->rtk_vel_east;
            gps_velocity.vector.y = driver->rtk_vel_north;
            gps_velocity.vector.z = driver->rtk_vel_up;

            gps_pose.pose.orientation = quat;
            gps_pose.pose.position = pt;

            rtk_odom_msg.header.stamp.fromSec(static_cast<double>(sbp_ned.tow) * 0.001); // = ros::Time::now( );
            // rtk_odom_msg->header.stamp = ros::Time::now( );

            rtk_odom_msg.pose.pose.position.x = gps_pose.pose.position.x;
            rtk_odom_msg.pose.pose.position.y = gps_pose.pose.position.y;
            rtk_odom_msg.pose.pose.position.z = gps_pose.pose.position.z;

            rtk_odom_msg.pose.pose.orientation.x = gps_pose.pose.orientation.x;
            rtk_odom_msg.pose.pose.orientation.y = gps_pose.pose.orientation.y;
            rtk_odom_msg.pose.pose.orientation.z = gps_pose.pose.orientation.z;
            rtk_odom_msg.pose.pose.orientation.w = gps_pose.pose.orientation.w;

            rtk_odom_msg.twist.twist.linear.x = gps_velocity.vector.x;
            rtk_odom_msg.twist.twist.linear.y = gps_velocity.vector.y;
            rtk_odom_msg.twist.twist.linear.z = gps_velocity.vector.z;

            rtk_odom_msg.twist.twist.angular.x = 0;
            rtk_odom_msg.twist.twist.angular.y = 0;
            rtk_odom_msg.twist.twist.angular.z = 0;

            rtk_odom_msg.header.frame_id = "odom";
            rtk_odom_msg.child_frame_id = "gps";

            // populate the pose covariance matrix if we have a good fix
            double h_covariance = pow(sbp_ned.h_accuracy * 1e-3, 2);
            double v_covariance = pow(sbp_ned.v_accuracy * 1e-3, 2);

            // Pose x/y/z covariance
            rtk_odom_msg.pose.covariance[0] = h_covariance; // x = 0, 0 in the 6x6 cov matrix
            rtk_odom_msg.pose.covariance[1] = 0;
            rtk_odom_msg.pose.covariance[2] = 0;

            rtk_odom_msg.pose.covariance[6] = 0;            // y = 1, 1
            rtk_odom_msg.pose.covariance[7] = h_covariance; // y = 1, 1
            rtk_odom_msg.pose.covariance[8] = 0;            // y = 1, 1

            rtk_odom_msg.pose.covariance[12] = 0;            // z = 2, 2
            rtk_odom_msg.pose.covariance[13] = 0;            // z = 2, 2
            rtk_odom_msg.pose.covariance[14] = v_covariance; // z = 2, 2

            // default angular pose to unknown
            rtk_odom_msg.pose.covariance[21] = 1.0e3; // x rotation = 3, 3
            rtk_odom_msg.pose.covariance[28] = 1.0e3; // y rotation = 4, 4
            rtk_odom_msg.pose.covariance[35] = 1.0e3; // z rotation = 5, 5

            // Populate linear part of Twist with last velocity reported: by vel_ned_callback
            // set up the Twist covariance matrix
            // FIXME: I don't know what the covariance of linear velocity should be.
            // 12/19 asked on swiftnav google group
            // GPS doesn't provide rotationl velocity
            rtk_odom_msg.twist.covariance[0] = driver->rtk_vel_h_covariance;  // x velocity = 0, 0 in the 6x6 cov matrix
            rtk_odom_msg.twist.covariance[7] = driver->rtk_vel_h_covariance;  // y velocity = 1, 1
            rtk_odom_msg.twist.covariance[14] = driver->rtk_vel_v_covariance; // z velocity = 2, 2

            rtk_odom_msg.twist.covariance[21] = 1.0e3; // x rotational velocity = 3, 3
            rtk_odom_msg.twist.covariance[28] = 1.0e3; // y rotational velocity = 4, 4
            rtk_odom_msg.twist.covariance[35] = 1.0e3; // z rotational velocity = 5, 5

            driver->rtk_pub.publish(rtk_odom_msg);

            /*
            driver->num_rtk_satellites = sbp_ned.n_sats;
            driver->rtk_north = rtk_odom_msg.pose.pose.position.x;
            driver->rtk_east = rtk_odom_msg.pose.pose.position.y;
            driver->rtk_height = rtk_odom_msg.pose.pose.position.z;
            driver->rtk_h_accuracy = sbp_ned.h_accuracy / 1000.0;
            driver->rtk_v_accuracy = sbp_ned.v_accuracy / 1000.0;


            if (driver->transform)
            {
                tf::Quaternion q;
                q.setRPY(0, 0, 0);
                driver->broadcaster_.sendTransform( tf::StampedTransform( tf::Transform(q, tf::Vector3(gps_pose.pose.position.x, gps_pose.pose.position.y, gps_pose.pose.position.z)), rtk_odom_msg.header.stamp,
                                            "odom", "gps"));
            }
            */
        }
        return;
    }

    void pos_llh_cov_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {
        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver vel_ned context void." << '\n';
            return;
        }
        class PIKSI *driver = (class PIKSI *)context;

        msg_pos_llh_cov_t sbp_pos_llh_cov = *(msg_pos_llh_cov_t *)msg;

        driver->llh_cov_n_n = sbp_pos_llh_cov.cov_n_n; /**< Estimated variance of northing [m^2] */
        driver->llh_cov_n_e = sbp_pos_llh_cov.cov_n_e; /**< Covariance of northing and easting [m^2] */
        driver->llh_cov_n_d = sbp_pos_llh_cov.cov_n_d; /**< Covariance of northing and downward measurement [m^2] */
        driver->llh_cov_e_e = sbp_pos_llh_cov.cov_e_e; /**< Estimated variance of easting [m^2] */
        driver->llh_cov_e_d = sbp_pos_llh_cov.cov_e_d; /**< Covariance of easting and downward measurement [m^2] */
        driver->llh_cov_d_d = sbp_pos_llh_cov.cov_d_d;

        nav_msgs::Odometry rtk_cov_msg; //( new nav_msgs::Odometry );
        rtk_cov_msg.header.stamp.fromSec(static_cast<double>(sbp_pos_llh_cov.tow) * 0.001);

        // x is e
        // y is n
        // z is d

        rtk_cov_msg.pose.covariance[0] = sbp_pos_llh_cov.cov_e_e;  // x = 0, 0 in the 6x6 cov matrix
        rtk_cov_msg.pose.covariance[7] = sbp_pos_llh_cov.cov_n_n;  // y = 1, 1
        rtk_cov_msg.pose.covariance[14] = sbp_pos_llh_cov.cov_d_d; // z = 2, 2

        rtk_cov_msg.pose.covariance[1] = sbp_pos_llh_cov.cov_n_e; // xy
        rtk_cov_msg.pose.covariance[6] = sbp_pos_llh_cov.cov_n_e; // yx

        rtk_cov_msg.pose.covariance[2] = sbp_pos_llh_cov.cov_e_d;  // xz
        rtk_cov_msg.pose.covariance[12] = sbp_pos_llh_cov.cov_e_d; // zx

        rtk_cov_msg.pose.covariance[8] = sbp_pos_llh_cov.cov_n_d;  // yz
        rtk_cov_msg.pose.covariance[13] = sbp_pos_llh_cov.cov_n_d; // zy

        driver->cov_pub.publish(rtk_cov_msg);
    }

    void vel_ned_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {
        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver vel_ned context void." << '\n';
            return;
        }

        class PIKSI *driver = (class PIKSI *)context;

        msg_vel_ned_t sbp_vel = *(msg_vel_ned_t *)msg;

        // save velocity in the Twist member of a private Odometry msg, from where it
        // will be pulled to populate a published Odometry msg next time a
        // msg_baseline_ned_t message is received
        driver->rtk_vel_north = sbp_vel.n / 1000.0;
        driver->rtk_vel_east = sbp_vel.e / 1000.0;
        driver->rtk_vel_up = -sbp_vel.d / 1000.0;
        driver->rtk_vel_h_covariance = pow(sbp_vel.h_accuracy * 1e-3, 2);
        driver->rtk_vel_v_covariance = pow(sbp_vel.v_accuracy * 1e-3, 2);

        return;
    }

    void PIKSI::publish_rtk_status()
    {
        if ((ros::Time::now() - last_publish).toSec() < rtk_publish_period)
        {
            return;
        }

        std::string pos = position_status_array[position_status_index];
        std::string rtk = rtk_status_array[rtk_status_index];
        std::string msg = "Position: " + pos + "    RTK: " + rtk;
        rtk_status_pub = nh.advertise<std_msgs::String>("gps/rtk/status", 1);
        std_msgs::String ros_msg;
        ros_msg.data = msg;
        rtk_status_pub.publish(ros_msg);
        last_publish = ros::Time::now();
    }

    void PIKSI::spin()
    {
        while (ros::ok())
        {
            boost::this_thread::interruption_point();
            PIKSI::spinOnce();
            heartbeat_diag.update();
            llh_diag.update();
            rtk_diag.update();
            spin_rate.sleep();
            publish_rtk_status();
        }
    }

    void PIKSI::spinOnce()
    {
        int ret;

        cmd_lock.lock();
        if (piksid < 0 && !PIKSIOpenNoLock())
        {
            cmd_lock.unlock();
            return;
        }

        ret = sbp_process(&state, &read_data);
        cmd_lock.unlock();
    }

    void PIKSI::DiagCB(diagnostic_updater::DiagnosticStatusWrapper &stat)
    {
        stat.summary(diagnostic_msgs::DiagnosticStatus::OK, "PIKSI status OK");
        boost::mutex::scoped_lock lock(cmd_lock);

        if (piksid < 0 && !PIKSIOpenNoLock())
        {
            stat.summary(diagnostic_msgs::DiagnosticStatus::ERROR, "Disconnected");
            return;
        }
        else if (open_failure_count > last_open_failure_count)
        {
            stat.summary(diagnostic_msgs::DiagnosticStatus::ERROR,
                         "Open Failure Count Increase");
        }
        else if (io_failure_count > last_io_failure_count)
        {
            stat.summary(diagnostic_msgs::DiagnosticStatus::WARN,
                         "I/O Failure Count Increase");
        }
        else if (0 != heartbeat_flags & 0x7)
        {
            stat.summary(diagnostic_msgs::DiagnosticStatus::ERROR,
                         "Piksi Error indicated by heartbeat flags");
        }

        stat.add("io_failure_count", io_failure_count);
        last_io_failure_count = io_failure_count;

        stat.add("open_failure_count", open_failure_count);
        last_open_failure_count = open_failure_count;

        stat.add("Heartbeat status (0 = good)", heartbeat_flags);
        stat.add("Number of satellites used in GPS RTK solution", num_rtk_satellites);
        stat.add("GPS RTK solution status (1 = good)", rtk_status);
        stat.add("GPS RTK meters north", rtk_north);
        stat.add("GPS RTK meters east", rtk_east);
        stat.add("GPS RTK height difference (m)", rtk_height);
        stat.add("GPS RTK horizontal accuracy (m)", rtk_h_accuracy);
        stat.add("GPS RTK velocity north", rtk_vel_north);
        stat.add("GPS RTK velocity east", rtk_vel_east);
        stat.add("GPS RTK velocity up", rtk_vel_up);
        stat.add("Number of satellites used for lat/lon", num_llh_satellites);
        stat.add("GPS lat/lon solution status", llh_status);
        stat.add("GPS latitude", llh_lat);
        stat.add("GPS longitude", llh_lon);
        stat.add("GPS altitude", llh_height);
        stat.add("GPS lat/lon horizontal accuracy (m)", llh_h_accuracy);
    }

}
