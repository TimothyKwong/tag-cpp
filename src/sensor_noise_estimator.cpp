#include "sensor_noise_estimator.hpp"

float NoiseVarianceEstimator::GetVariance(
    const std::vector<float>& samples
) {
    if (samples.size() < 2) { return default_variance; }

    float mean = 0.0f;
    for (float v : samples) { mean += v; }
    mean /= samples.size();

    float var = 0.0f;
    for (float v : samples) 
    {
        float diff = v - mean;
        var += diff * diff;
    }

    return var / (samples.size() - 1);
}
