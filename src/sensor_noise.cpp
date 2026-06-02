#include "sensor_noise.hpp"

#include <iostream>

SensorNoiseModel::SensorNoiseModel(
    const SensorNoiseConfig& cfg
) : random_engine(),
    gaussian_sampler(random_engine.randgaussian(cfg.gaussian_mean, cfg.gaussian_stddev)),
    uniform_sampler(random_engine.randfloat(0.0f, 1.0f)),
    dropout_prob(cfg.dropout_prob),
    quantization_step(cfg.quantization_step),
    bias(cfg.bias),
    enabled_NoiseTypes(cfg.types)
{}

void SensorNoiseModel::addNoiseType(NoiseType type) 
{
    this->enabled_NoiseTypes.push_back(type);
}

void SensorNoiseModel::setDropoutProbability(float prob) 
{
    dropout_prob = prob;
}

void SensorNoiseModel::setQuantizationStep(float step) 
{
    quantization_step = step;
}

void SensorNoiseModel::setBias(float b) 
{
    bias = b;
}

float SensorNoiseModel::quantize(float v)
{
    return std::round(v / quantization_step) * quantization_step;
}

float SensorNoiseModel::get_noise()
{
    float value = 0.0f;

    for (const auto& type : enabled_NoiseTypes) 
    {
        switch (type) {
            case NoiseType::Gaussian: {
                value += gaussian_sampler();
                break;
            }

            case NoiseType::Dropout: {
                if (uniform_sampler() > dropout_prob) {
                    value += gaussian_sampler();
                }
                break;
            }

            case NoiseType::Quantization: {
                value = quantize(value);
                break;
            }

            case NoiseType::Bias: {
                value += bias;
                break;
            }

            default: {  break; }
        }
    }
    
    return value;
}