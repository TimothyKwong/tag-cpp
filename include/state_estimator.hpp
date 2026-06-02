#pragma once

#include "math_types.hpp"
#include "agent_types.hpp"

class StateEstimator 
{
public:
    StateEstimator() = default;
    virtual ~StateEstimator() = default;

    virtual void Predict(
        AgentBeliefState& belief,
        const Vec3& control,
        const float dt
    ) = 0;

    virtual void Correct(
        AgentBeliefState& belief,
        AgentBeliefState& prev_belief,
        const Vec3& measurement,
        const Mat3x3& measurement_noise,
        const float dt
    ) = 0;
};