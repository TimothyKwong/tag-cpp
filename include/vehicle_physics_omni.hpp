#pragma once

#include "math_types.hpp"
#include "vehicle_physics.hpp"

#include <box2d/box2d.h>

#include <cmath>

class OmniPhysics : public VehiclePhysics
{
    public:
    OmniPhysics(DynamicsCoefficients coeffs) : VehiclePhysics(coeffs) {}
    virtual ~OmniPhysics() = default;

    protected:
    void ApplyWheelForces(b2Body* body, Vec3 twist, float dt) override;
};