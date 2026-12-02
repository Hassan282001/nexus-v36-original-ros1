#include "enDat21_encoder.h"
#include <assert.h>
#include "conversion_helper.h"
#include <iostream>

EnDat21_EncoderValue::EnDat21_EncoderValue(const double &home_position, const double &gear_ratio, const bool polarity)
{
    m_home_position = home_position;
    m_home_position_int = static_cast<int32_t>(m_home_position);
    m_gear_ratio = gear_ratio;
    m_polarity = polarity;
    m_gear_ratio_div_pi_2 = m_gear_ratio / PI_2;
    m_gear_ratio_div_pi_2_inv = 1.0 / m_gear_ratio_div_pi_2;
    m_rad_per_count_div_gear_ratio = RAD_PER_COUNT / m_gear_ratio;
    m_gear_ratio_div_pi_2_inv_div_counts_per_rev = m_gear_ratio_div_pi_2_inv / COUNTS_PER_REV;
    m_gear_ratio_div_pi_2_mul_counts_per_rev = m_gear_ratio_div_pi_2 * COUNTS_PER_REV;
}

EnDat21_EncoderValue::~EnDat21_EncoderValue()
{
}

void EnDat21_EncoderValue::updateHomePosition(const double& home_position) 
{
    std::lock_guard<std::mutex> lck(m_home_mutex);
    m_home_position = home_position;
    m_home_position_int = static_cast<int32_t>(m_home_position);
}

void EnDat21_EncoderValue::countTodrive(double &val) const
{
    val = val / SCALING;
}

void EnDat21_EncoderValue::driveToCount(double &val) const
{
    val = val * SCALING;
}

// val is count wrt home
// output is val in rad wrt home
void EnDat21_EncoderValue::countToRad(double &val) 
{
    std::lock_guard<std::mutex> lck(m_home_mutex);
    int32_t offset_counts = static_cast<int32_t>(val) - m_home_position_int;
    val = static_cast<double>(offset_counts) * m_rad_per_count_div_gear_ratio;
    normalize_angle(val);
    if (!m_polarity)
        val = -1 * val;
}

// val is velocity in counts / second
// output is val in rads / second
void EnDat21_EncoderValue::velocityCountToRad(double &val) const
{
    val = val * m_gear_ratio_div_pi_2_inv_div_counts_per_rev; // val is now in rev / second
    if (!m_polarity)
        val = -1 * val;
}

// val is velocity in rad / second
// output is val in count / second
void EnDat21_EncoderValue::velocityRadToCount(double &val) const
{
    val = val * m_gear_ratio_div_pi_2_mul_counts_per_rev; // val is now rev / second
    if (!m_polarity)
        val = -1 * val;
}

// val is rad wrt home
// output is count wrt home
void EnDat21_EncoderValue::absoluteRadToCount(double &val) 
{
    std::lock_guard<std::mutex> lck(m_home_mutex);
    double interim = val * m_gear_ratio_div_pi_2_mul_counts_per_rev; // revolutions

    int32_t required_count;
    if (m_polarity)
        required_count = m_home_position_int + static_cast<int32_t>(interim);
    else
        required_count = m_home_position_int - static_cast<int32_t>(interim);

    standardize_count(required_count);
    val = static_cast<double>(required_count);
}
