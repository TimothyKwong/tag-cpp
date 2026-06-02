#pragma once

#include "random_engine.hpp"

#include <cmath>
#include <vector>
#include <unordered_map>
#include <functional>

enum class NoiseType
{
    NoNoise,
    Gaussian,
    Dropout,
    Quantization,
    Bias
};

struct SensorNoiseConfig 
{
    std::vector<NoiseType> types;
    float gaussian_mean;
    float gaussian_stddev;
    float dropout_prob;
    float quantization_step;
    float bias;

    SensorNoiseConfig(
        std::vector<NoiseType> types_   = {NoiseType::Gaussian},
        float gaussian_mean_            = 0.1f,
        float gaussian_stddev_          = 0.1f,
        float dropout_prob_             = 0.0f,
        float quantization_step_        = 0.1f,
        float bias_                     = 0.0f
    ) : types(std::move(types_)),
        gaussian_mean(gaussian_mean_),
        gaussian_stddev(gaussian_stddev_),
        dropout_prob(dropout_prob_),
        quantization_step(quantization_step_),
        bias(bias_)
    {}
};

class SensorNoiseModel
{
    public:
    SensorNoiseModel(const SensorNoiseConfig& cfg);
    virtual ~SensorNoiseModel() = default;

    float get_noise();

    void addNoiseType(NoiseType type);
    void setDropoutProbability(float prob);
    void setQuantizationStep(float step);
    void setBias(float b);
    
    private:
    RandomEngine random_engine;
    std::function<float()> gaussian_sampler;
    std::function<float()> uniform_sampler;

    float dropout_prob;
    float quantization_step;
    float bias;

    std::vector<NoiseType> enabled_NoiseTypes;

    float quantize(float v);
};
