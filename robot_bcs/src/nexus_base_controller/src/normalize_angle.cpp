#include "normalize_angle.h"

void normalize_angle(double &phi)
{

    while (phi > M_PI)
    {
        phi = phi - 2 * M_PI;
    }

    while (phi < -M_PI)
    {
        phi = phi + 2 * M_PI;
    }
}
