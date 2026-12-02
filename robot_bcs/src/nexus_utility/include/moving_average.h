#ifndef MOVING_AVERAGE_H_
#define MOVING_AVERAGE_H_

#include <algorithm>

template <typename T, typename Total, size_t N>
class Moving_Average
{
public:
    Moving_Average &operator()(T sample)
    {
        total_ += sample;
        if (num_samples_ < N)
            samples_[num_samples_++] = sample;
        else
        {
            T &oldest = samples_[num_samples_++ % N];
            total_ -= oldest;
            oldest = sample;
        }
        return *this;
    }

    operator double() const { return total_ / std::min(num_samples_, N); }

private:
    T samples_[N];
    size_t num_samples_{0};
    Total total_{0};
};

template <typename T, typename Total, size_t N>
class Moving_Variance
{
public:
    Moving_Variance &operator()(T sample)
    {
        total_ += sample;
        if (num_samples_ < N)
            samples_[num_samples_++] = sample;
        else
        {
            T &oldest = samples_[num_samples_++ % N];
            total_ -= oldest;
            oldest = sample;
        }

        return *this;
    }

    operator double() const
    {
        double mean = total_ / std::min(num_samples_, N);

        double variance = 0;
        for (size_t i = 0; i < std::min(num_samples_, N); i++)
        {
            variance += pow((samples_[i] - mean), 2);
        }
        return variance /= (std::min(num_samples_, N));
    }

private:
    T samples_[N];
    size_t num_samples_{0};
    Total total_{0};
};

#endif