#ifndef ENDAT21_ENCODERVALUE
#define ENDAT21_ENCODERVALUE
#include "enDat21_encoder_constants.h"
#include <assert.h>
#include "conversion_helper.h"
#include <mutex>

class EnDat21_EncoderValue
{
private:
public:
    EnDat21_EncoderValue(const double &home_position, const double &gear_ratio, const bool polarity = true);

    ~EnDat21_EncoderValue();

    void updateHomePosition(const double& home_position) ;

    void countTodrive(double &val) const;

    void driveToCount(double &val) const;

    // val is count wrt home
    // output is val in rad wrt home
    void countToRad(double &val) ;

    // val is velocity in counts / second
    // output is val in rads / second
    void velocityCountToRad(double &val) const;

    // val is velocity in rad / second
    // output is val in count / second
    void velocityRadToCount(double &val) const;

    // val is rad wrt home
    // output is count wrt home
    void absoluteRadToCount(double &val) ;

    std::mutex m_home_mutex;
    double m_gear_ratio;
    double m_gear_ratio_div_pi_2;
    double m_gear_ratio_div_pi_2_inv;
    double m_home_position;
    int32_t m_home_position_int;
    double m_rad_per_count_div_gear_ratio;
    double m_gear_ratio_div_pi_2_inv_div_counts_per_rev;
    double m_gear_ratio_div_pi_2_mul_counts_per_rev;
    bool m_polarity = true;
};

#endif