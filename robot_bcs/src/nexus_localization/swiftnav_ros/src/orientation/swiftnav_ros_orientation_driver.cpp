#include "swiftnav_ros/swiftnav_ros_orientation_driver.h"
#include <libsbp/system.h>
#include <libsbp/navigation.h>
#include <libsbp/orientation.h>

#include <iomanip>
#include <math.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/NavSatStatus.h>
#include <sensor_msgs/TimeReference.h>

#include <geometry_msgs/PointStamped.h>

#include <ros/time.h>
#include <tf/tf.h>

namespace swiftnav_ros
{
    PIKSI::PIKSI(const ros::NodeHandle &_nh,
                 const ros::NodeHandle &_nh_priv,
                 const std::string _port) : nh(_nh),
                                            nh_priv(_nh_priv),
                                            port(_port),
                                            frame_id("gps_orient"),
                                            piksid(-1),

                                            heartbeat_diag(nh, nh_priv, "ppiksi_time_diag"),
                                            llh_diag(nh, nh_priv, "ppiksi_llh_diag"),
                                            rtk_diag(nh, nh_priv, "ppiksi_rtk_diag"),

                                            // min_llh_rate( 0.5 ),
                                            // max_llh_rate( 50.0 ),
                                            min_rtk_rate(0.5),
                                            max_rtk_rate(50.0),
                                            min_heartbeat_rate(0.5),
                                            max_heartbeat_rate(50.0),

                                            // llh_pub_freq( diagnostic_updater::FrequencyStatusParam(
                                            //             &min_llh_rate, &max_llh_rate, 0.1, 50 ) ),
                                            // rtk_pub_freq( diagnostic_updater::FrequencyStatusParam(
                                            //             &min_rtk_rate, &max_rtk_rate, 0.1, 50 ) ),
                                            heartbeat_pub_freq(diagnostic_updater::FrequencyStatusParam(
                                                &min_rtk_rate, &max_rtk_rate, 0.1, 50)),

                                            io_failure_count(0),
                                            last_io_failure_count(0),
                                            open_failure_count(0),
                                            last_open_failure_count(0),
                                            heartbeat_flags(0),

                                            // num_llh_satellites( 0 ),
                                            // llh_status( 0 ),
                                            // llh_lat( 0.0 ),
                                            // llh_lon( 0.0 ),
                                            // llh_height( 0.0 ),
                                            // llh_h_accuracy( 0.0 ),
                                            hdop(1.0),

                                            // rtk_status( 0 ),
                                            // num_rtk_satellites( 0 ),
                                            // rtk_north( 0.0 ),
                                            // rtk_east( 0.0 ),
                                            // rtk_height( 0.0 ),
                                            rtk_h_accuracy(0.04), // 4cm

                                            spin_rate(2000), // call sbp_process this fast to avoid dropped msgs
                                            spin_thread(&PIKSI::spin, this)
    {
        cmd_lock.unlock();
        heartbeat_diag.setHardwareID("piksi heartbeat");
        heartbeat_diag.add(heartbeat_pub_freq);

        // llh_diag.setHardwareID( "piksi lat/lon" );
        // llh_diag.add( llh_pub_freq );

        // rtk_diag.setHardwareID( "piksi rtk" );
        // rtk_diag.add( "Piksi Status", this, &PIKSI::DiagCB );
        // rtk_diag.add( rtk_pub_freq );

        nh_priv.param("frame_id", frame_id, (std::string) "gps_orient");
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

        sbp_register_callback(&state, SBP_MSG_HEARTBEAT, &heartbeat_callback, (void *)this, &heartbeat_callback_node);
        //		sbp_register_callback(&state, SBP_MSG_GPS_TIME, &time_callback, (void*) this, &time_callback_node);
        //		sbp_register_callback(&state, SBP_MSG_POS_LLH, &pos_llh_callback, (void*) this, &pos_llh_callback_node);
        //		sbp_register_callback(&state, SBP_BASELINE_ECEF, &baseline_ecefCallback, (void*) this, &baseline_ecef_callback_node);
        sbp_register_callback(&state, SBP_MSG_BASELINE_NED, &baseline_ned_callback, (void *)this, &baseline_ned_callback_node);
        //		sbp_register_callback(&state, SBP_VEL_ECEF, &vel_ecefCallback, (void*) this, &vel_ecef_callback_node);
        //		sbp_register_callback(&state, SBP_MSG_VEL_NED, &vel_ned_callback, (void*) this, &vel_ned_callback_node);
        sbp_register_callback(&state, SBP_MSG_BASELINE_HEADING, &baseline_heading_callback, (void *)this, &baseline_heading_callback_node);
        sbp_register_callback(&state, SBP_MSG_ANGULAR_RATE, &baseline_angular_callback, (void *)this, &baseline_angular_callback_node);

        std::string pause_interface_name = "pause_robot_interface_gps_orientation";
        m_pause_robot_client = std::make_shared<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>>(pause_interface_name, true);

        // llh_pub = nh.advertise<sensor_msgs::NavSatFix>( "gps/fix", 1 );
        // rtk_pub = nh.advertise<nav_msgs::Odometry>( "gps/rtkfix", 1 );
        orientation_pub = nh.advertise<nav_msgs::Odometry>("gps/Orientation", 1);
        // point_pub = nh.advertise<geometry_msgs::PointStamped>( "gps/OrientPoint", 1 );
        // time_pub = nh.advertise<sensor_msgs::TimeReference>( "gps/time", 1 );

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
        /*
        if( llh_pub )
            llh_pub.shutdown( );
        if( time_pub )
            time_pub.shutdown( );
        */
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

    /*
        void time_callback(u16 sender_id, u8 len, u8 msg[], void *context)
        {
            if ( context == NULL )
            {
                std::cerr << "Critical Error: Pisk SBP driver time context void." << '\n';
                return;
            }

            class PIKSI *driver = (class PIKSI*) context;

            msg_gps_time_t time = *(msg_gps_time_t*) msg;
        if ((time.flags&0x7) != 0) {

          sensor_msgs::TimeReferencePtr time_msg( new sensor_msgs::TimeReference );

          time_msg->header.frame_id = driver->frame_id;
          time_msg->header.stamp = ros::Time::now( );

          time_msg->time_ref.sec = time.tow;
          time_msg->source = "gps";

          driver->time_pub.publish( time_msg );
        }


            return;
        }
    */
    /*
        void pos_llh_callback(u16 sender_id, u8 len, u8 msg[], void *context)
        {
            if ( context == NULL )
            {
                std::cerr << "Critical Error: Pisk SBP driver pos_llh context void." << '\n';
                return;
            }

            class PIKSI *driver = (class PIKSI*) context;

            msg_pos_llh_t llh = *(msg_pos_llh_t*) msg;

              // populate diagnostic data
              driver->llh_pub_freq.tick( );
              driver->llh_status |= llh.flags;

        if ((llh.flags&0x7) != 0) {

          sensor_msgs::NavSatFixPtr llh_msg( new sensor_msgs::NavSatFix );

          llh_msg->header.frame_id = driver->frame_id;
          llh_msg->header.stamp = ros::Time::now( );

          llh_msg->status.status = 0;
          llh_msg->status.service = 1;

          llh_msg->latitude = llh.lat;
          llh_msg->longitude = llh.lon;
          llh_msg->altitude = llh.height;

          // populate the covariance matrix
          double h_covariance = llh.h_accuracy * llh.h_accuracy * 10e-6;
          double v_covariance = llh.v_accuracy * llh.v_accuracy * 10e-6;
          llh_msg->position_covariance[0]  = h_covariance;   // x = 0, 0
          llh_msg->position_covariance[4]  = h_covariance;   // y = 1, 1
          llh_msg->position_covariance[8]  = v_covariance;   // z = 2, 2

          driver->llh_pub.publish( llh_msg );

              driver->num_llh_satellites = llh.n_sats;
              driver->llh_lat = llh.lat;
              driver->llh_lon = llh.lon;
              driver->llh_height = llh.height;
              driver->llh_h_accuracy = llh.h_accuracy / 1000.0;
              driver->llh_v_accuracy = llh.v_accuracy / 1000.0;
        }
            return;
        }
    */

    void baseline_ned_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {

        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver baseline context void." << '\n';
            return;
        }

        class PIKSI *driver = (class PIKSI *)context;

        msg_baseline_ned_t sbp_ned = *(msg_baseline_ned_t *)msg;

        if ((sbp_ned.flags & 0x7) != 0)
        {
            double h_covariance = pow(sbp_ned.h_accuracy * 1e-3, 2);
            double v_covariance = pow(sbp_ned.v_accuracy * 1e-3, 2);

            driver->rtk_h_accuracy = h_covariance;
            driver->rtk_v_accuracy = v_covariance;
        }
        return;
    }

    void baseline_angular_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {

        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver baseline context void." << '\n';
            return;
        }

        class PIKSI *driver = (class PIKSI *)context;
        msg_angular_rate_t sbp_angular_rate = *(msg_angular_rate_t *)msg;

        driver->rtk_angular = sbp_angular_rate.z * 0.000001;

        return;
    }

    void baseline_heading_callback(u16 sender_id, u8 len, u8 msg[], void *context)
    {

        if (context == NULL)
        {
            std::cerr << "Critical Error: Pisk SBP driver baseline context void." << '\n';
            return;
        }

        class PIKSI *driver = (class PIKSI *)context;

        msg_baseline_heading_t sbp_heading = *(msg_baseline_heading_t *)msg;

        // save diagnostic data
        // driver->rtk_pub_freq.tick( );
        // driver->rtk_status = sbp_heading.flags;

        if ((sbp_heading.flags & 0x7) == 0)
        {
            ROS_WARN("Do not have RTK FIX on Orientation GPS");
            if (!driver->m_paused)
            {
                if (driver->m_pause_robot_client->isServerConnected())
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
                if (driver->m_pause_robot_client->isServerConnected())
                {
                    nexus_pause_control::PauseGoal goal;
                    goal.pause = false;
                    driver->m_pause_robot_client->sendGoalAndWait(goal);
                    driver->m_paused = false;
                }
            }

            nav_msgs::OdometryPtr rtk_odom_msg(new nav_msgs::Odometry);

            geometry_msgs::PointStamped point_msg;

            // rtk_odom_msg->header.frame_id = driver->frame_id;
            rtk_odom_msg->header.frame_id = "map";
            rtk_odom_msg->child_frame_id = "base_link";

            // For best accuracy, header.stamp should maybe get tow converted to ros::Time
            rtk_odom_msg->header.stamp = ros::Time::now();

            // convert to meters from mm, and NED to ENU
            rtk_odom_msg->pose.pose.position.x = 0;
            rtk_odom_msg->pose.pose.position.y = 0;
            rtk_odom_msg->pose.pose.position.z = 0;

            float degrees = 0.001 * float(sbp_heading.heading);

            float a1 = 360.0 - degrees;
            if (a1 < degrees)
            {
                degrees = -1 * a1;
            }

            double yaw = -1 * (3.14159 / 180) * (degrees) - (3.14159 / 2);

            tf::Quaternion q = tf::createQuaternionFromRPY(0, 0, yaw);

            // Set orientation to 0; GPS doesn't provide orientation
            rtk_odom_msg->pose.pose.orientation.x = q.x();
            rtk_odom_msg->pose.pose.orientation.y = q.y();
            rtk_odom_msg->pose.pose.orientation.z = q.z();
            rtk_odom_msg->pose.pose.orientation.w = q.w();

            // Pose x/y/z covariance
            rtk_odom_msg->pose.covariance[0] = 1.0e3;  // x = 0, 0 in the 6x6 cov matrix
            rtk_odom_msg->pose.covariance[7] = 1.0e3;  // y = 1, 1
            rtk_odom_msg->pose.covariance[14] = 1.0e3; // z = 2, 2

            // default angular pose to unknown
            rtk_odom_msg->pose.covariance[21] = 1.0e3;                                  // x rotation = 3, 3
            rtk_odom_msg->pose.covariance[28] = 1.0e3;                                  // y rotation = 4, 4
            rtk_odom_msg->pose.covariance[35] = 1.41421356237 * driver->rtk_h_accuracy; // z rotation = 5, 5

            // Populate linear part of Twist with last velocity reported: by vel_ned_callback
            rtk_odom_msg->twist.twist.linear.x = 0;
            rtk_odom_msg->twist.twist.linear.y = 0;
            rtk_odom_msg->twist.twist.linear.z = 0;

            // Set angular velocity to 0 - GPS doesn't provide angular velocity
            rtk_odom_msg->twist.twist.angular.x = 0;
            rtk_odom_msg->twist.twist.angular.y = 0;
            rtk_odom_msg->twist.twist.angular.z = -1 * (3.1415 / 180) * driver->rtk_angular; // why is this negative?

            // set up the Twist covariance matrix
            // FIXME: I don't know what the covariance of linear velocity should be.
            // 12/19 asked on swiftnav google group
            // GPS doesn't provide rotationl velocity
            rtk_odom_msg->twist.covariance[0] = 1.0e3;  // x velocity = 0, 0 in the 6x6 cov matrix
            rtk_odom_msg->twist.covariance[7] = 1.0e3;  // y velocity = 1, 1
            rtk_odom_msg->twist.covariance[14] = 1.0e3; // z velocity = 2, 2
            rtk_odom_msg->twist.covariance[21] = 1.0e3; // x rotational velocity = 3, 3
            rtk_odom_msg->twist.covariance[28] = 1.0e3; // y rotational velocity = 4, 4
            rtk_odom_msg->twist.covariance[35] = 1.0e3; // z rotational velocity = 5, 5

            driver->orientation_pub.publish(rtk_odom_msg);
        }

        return;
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
        // stat.add( "Number of satellites used in GPS RTK solution", num_rtk_satellites );
        // stat.add( "GPS RTK solution status (1 = good)", rtk_status );
        // stat.add( "GPS RTK meters north", rtk_north );
        // stat.add( "GPS RTK meters east", rtk_east );
        // stat.add( "GPS RTK height difference (m)", rtk_height );
        // stat.add( "GPS RTK horizontal accuracy (m)", rtk_h_accuracy );
        // stat.add( "GPS RTK velocity north", rtk_vel_north );
        // stat.add( "GPS RTK velocity east", rtk_vel_east );
        // stat.add( "GPS RTK velocity up", rtk_vel_up );
        // stat.add( "Number of satellites used for lat/lon", num_llh_satellites);
        // stat.add( "GPS lat/lon solution status", llh_status );
        // stat.add( "GPS latitude", llh_lat );
        // stat.add( "GPS longitude", llh_lon );
        // stat.add( "GPS altitude", llh_height );
        // stat.add( "GPS lat/lon horizontal accuracy (m)", llh_h_accuracy);
    }

}
