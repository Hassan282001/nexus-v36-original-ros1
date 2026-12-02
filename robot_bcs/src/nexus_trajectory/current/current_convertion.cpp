#include "current_conversion.hpp"

namespace current_conversion
{
    double physicalToDrive(const double &val)
    {
        double v = val * PHYSICAL_TO_DRIVE_CONVERSION;
        return v;
    }

    double driveToPhysical(const double &val)
    {
        double v = val * DRIVE_TO_PHYSICAL_CONVERSION;
        return v;
    }

}

namespace voltage_conversion
{
    double physicalToDrive(const double &val)
    {
        double v = val * PHYSICAL_TO_DRIVE_CONVERSION;
        return v;
    }

    double driveToPhysical(const double &val)
    {
        double v = val * DRIVE_TO_PHYSICAL_CONVERSION;
        return v;
    }

}
