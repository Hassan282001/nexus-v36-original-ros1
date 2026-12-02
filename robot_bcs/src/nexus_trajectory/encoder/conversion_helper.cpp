#include "conversion_helper.h"

void standardize_count(int32_t &count)
{
    while (count < 0)
    {
        count = MAX_ENCODER_VALUE + count + 1;
    }
}

void normalize_angle(double &heading)
{

    while (heading > PI)
    {
        heading = heading - PI_2;
    }

    while (heading < -PI)
    {
        heading = heading + PI_2;
    }
}
