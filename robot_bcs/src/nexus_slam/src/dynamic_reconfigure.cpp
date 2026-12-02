#include "slam.h"

void FastSLAM_BASE::negativeInformationCb(bool value)
{
    m_negative_information = value;
}
void FastSLAM_BASE::chi2QuantileCb(double value)
{
    m_chi2quantile = value;
}
void FastSLAM_BASE::essThresholdCb(double value)
{
    m_ess_threshold = value;
}