#ifndef CURRENT_CONVERSION_H_
#define CURRENT_CONVERSION_H_

#include "enDat21_encoder_constants.h"
#include <stdint.h>
#include <cmath>

namespace current_conversion
{
    static constexpr double K_P = 40; // TODO check this.
    static constexpr double PHYSICAL_TO_DRIVE_CONVERSION = pow(2.0, 13.0) / K_P;
    static constexpr double DRIVE_TO_PHYSICAL_CONVERSION = 1.0 / PHYSICAL_TO_DRIVE_CONVERSION;

    double physicalToDrive(const double &val);
    double driveToPhysical(const double &val);

}

namespace voltage_conversion
{
    static constexpr double K_OV = 89; // TODO check this.
    static constexpr double PHYSICAL_TO_DRIVE_CONVERSION = pow(2.0, 14.0) / (1.05 * K_OV);
    static constexpr double DRIVE_TO_PHYSICAL_CONVERSION = 1.0 / PHYSICAL_TO_DRIVE_CONVERSION;

    double physicalToDrive(const double &val);
    double driveToPhysical(const double &val);
}

#endif
