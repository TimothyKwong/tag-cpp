#pragma once

#include <vector>

class NoiseVarianceEstimator 
{
    public:
    static float GetVariance(const std::vector<float>& samples);

    private:
    static constexpr float default_variance = 1e-3f;
};
