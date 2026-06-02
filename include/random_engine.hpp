#pragma once

#include <random>
#include <chrono>
#include <vector>
#include <cassert>
#include <optional>

class RandomEngine 
{
    public:
    RandomEngine(std::optional<unsigned int> seed = std::nullopt) 
    {
        if (seed.has_value()) {
            reseed_deterministic(seed.value());
        } else {
            reseed_stochastic();
        }
    }

    bool is_deterministic()
    {
        return this->is_determinism;
    }

    // Re-seed generator
    void reseed_deterministic(unsigned int seed) 
    {
        generator.seed(seed);
        this->is_determinism = true;
        this->seed = seed;
    }

    void reseed_stochastic()
    {
        unsigned int s = static_cast<unsigned int>(
            std::chrono::high_resolution_clock::now().time_since_epoch().count()
        );
        generator.seed(s);
        this->is_determinism = false;
        this->seed = s;
    }

    std::function<bool()> randbool()
    {
        std::bernoulli_distribution dist(0.5);
        return [this, dist]() mutable {
            return dist(generator);
        };
    }

    // Get a random integer in range [min, max]
    std::function<int()> randint(
        int min, 
        int max
    ) {
        assert(max >= min && "randint called with max < min");
        std::uniform_int_distribution<int> dist(min, max);
        return [dist, this]() mutable { 
            return dist(generator); 
        };
    }

    // Get a random float in range [min, max)
    std::function<float()> randfloat(
        float min = 0.0f, 
        float max = 1.0f
    ) {
        assert(max >= min && "randfloat called with max < min");
        std::uniform_real_distribution<float> dist(min, max);
        return [dist, this]() mutable {
            return dist(generator);
        };
    }

    std::function<float()> randgaussian(
        float mean = 0.0f,
        float sd = 0.1f
    ) {
        std::normal_distribution<float> gaussian_dist(mean, sd);
        return [gaussian_dist, this]() mutable {
            return gaussian_dist(generator);
        };
    }

    std::mt19937& get_generator() { return generator; }

    private:
    std::mt19937 generator;
    bool is_determinism;
    unsigned int seed;
};