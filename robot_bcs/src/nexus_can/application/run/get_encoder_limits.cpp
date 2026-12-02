#include "enDat21_encoder.h"
#include <iostream>
#include <ros/console.h>

int main(int argc, char *argv[])
{

    double home_position;
    if (argc > 1)
    {
        home_position = atof(argv[1]);
    }

    const double gear_ratio = 10;
    double max_angle = M_PI / 2;
    double min_angle = -M_PI / 2;

    EnDat21_EncoderValue encoder = EnDat21_EncoderValue(home_position, gear_ratio, true);

    encoder.absoluteRadToCount(max_angle);
    encoder.absoluteRadToCount(min_angle);

    ROS_INFO_STREAM(std::fixed << "max count " << max_angle);
    ROS_INFO_STREAM(std::fixed << "min count " << min_angle);

    return 0;
}