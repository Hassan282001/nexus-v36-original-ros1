#pragma once
#include <string>

static int NAVIGATION_STATE_COUNT = 8;

enum NAVIGATION_STATE
{
    IDLE,
    ALIGNMENT,
    ALIGNMENT_CTE,
    NAVIGATING,
    OVER_CROP_ROW
};

enum NODE_EXECUTION_STATUS
{
    NO_ERROR,
    ERROR_PATH_TOLERANCE,
    ERROR_ORIENTATION,
    ERROR_MISSING_ODOMETRY,
    ERROR_OUTSIDE_SAFETY_ZONE,
};

static std::string NODE_EXECUTION_STATUS_STR[5] = {
    "No error",
    "Path tolerance",
    "Orientation",
    "Missing odometry",
    "Outside safety zone",
};
static std::string NAVIGATION_STATE_STR[5] = {
    "Idle",
    "Alignment",
    "Precision Alignment",
    "Navigation",
    "Over crop row",
};
