#include "enDat21_encoder.h"
#include <iostream>
#include <ros/console.h>

int main()
{

    // double encoder_velocity  = 1066.7;
    double encoder_velocity = 5200;

    const double home_position = 31146867;
    const double gear_ratio = 1;

    EnDat21_EncoderValue encoder = EnDat21_EncoderValue(home_position, gear_ratio, true);

    encoder.velocityCountToRad(encoder_velocity);

    ROS_INFO_STREAM("velocity in rad / s" << encoder_velocity);
    ROS_INFO_STREAM("velocity in rpm " << encoder_velocity * 9.5493);

    return 0;
}