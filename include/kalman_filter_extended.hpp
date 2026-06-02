#pragma once

#include "state_estimator.hpp"

class ExtendedKalmanFilter : public StateEstimator
{
public:
    ExtendedKalmanFilter() = default;
    ~ExtendedKalmanFilter() override = default;

    void Predict(
        AgentBeliefState& belief,
        const Vec3& control,
        const float dt
    ) override;

    void Correct(
        AgentBeliefState& belief,
        AgentBeliefState& prev_belief,
        const Vec3& measurement,
        const Mat3x3& measurement_noise,
        const float dt
    ) override;
};
