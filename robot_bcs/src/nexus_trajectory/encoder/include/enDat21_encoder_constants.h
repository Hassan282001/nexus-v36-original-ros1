#ifndef ENCODER_CONSTANTS_H_
#define ENCODER_CONSTANTS_H_

#include <stdint.h>
#include <cmath>

static constexpr double POSITIONS_PER_ENC_REV = 262144;
static constexpr double REV_PER_ENC_REV = 32.0;

static constexpr double COUNTS_PER_REV = POSITIONS_PER_ENC_REV / REV_PER_ENC_REV;

static constexpr double NUM_REVS = 4096;
static constexpr int32_t MAX_ENCODER_VALUE = static_cast<int32_t>((POSITIONS_PER_ENC_REV * NUM_REVS) - 1);
static constexpr double ENC_REV_PER_COUNT = 1.0 / POSITIONS_PER_ENC_REV;

static constexpr double INTERPOLATION = 128;
static constexpr double SAMPLING_FREQUENCY = 20000;
static constexpr double SCALING = INTERPOLATION * SAMPLING_FREQUENCY / pow(2.0, 17.0);

static constexpr double PI = 3.141592653589793238462643383279502884197169399375105820974944592307816406286208998628034825;
static constexpr double PI_2 = 2 * PI;

static constexpr double RAD_PER_COUNT = ENC_REV_PER_COUNT * REV_PER_ENC_REV * PI_2;
#endif