#ifndef IMU_HANDLER_
#define IMU_HANDLER_

#include "swiftnav_ros/sbp_device.h"
#include <libsbp/sbp.h>
#include <libsbp/imu.h>
#include <ros/ros.h>
#include <ros/rate.h>
#include <tf/tf.h>
#include <sensor_msgs/Imu.h>
#include <optional>

class RosImuHandler
{
public:
    RosImuHandler();
    bool convertSbpToRos(const msg_imu_raw_t &sbp_msg, const uint8_t len,
                         sensor_msgs::Imu &ros_msg);

    void callbackToImuAux(const msg_imu_aux_t &msg, const uint8_t len);

private:
    std::optional<double> acc_scale_;
    std::optional<double> gyro_scale_;
};

#endif