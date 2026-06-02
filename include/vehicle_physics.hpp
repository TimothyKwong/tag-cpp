#pragma once

#include "math_types.hpp"
#include <box2d/box2d.h>
#include <cmath>

struct DynamicsCoefficients
{
    // Arbitrary coefficients for vehicle dynamics
    float lateral_friction = 0.25f;
    float rolling_drag = 0.25f;
};

class VehiclePhysics 
{
    public:
    VehiclePhysics(DynamicsCoefficients coeffs): coefficient(coeffs) {}
    virtual ~VehiclePhysics() = default;

    void ApplyVehiclePhysics(b2Body* body, Vec3 twist, float dt);
    
    protected:
    DynamicsCoefficients coefficient;

    virtual void ApplyWheelForces(b2Body* body, Vec3 twist, float dt) = 0;
    void ApplyLateralFriction(b2Body* body, float lateral_friction);
    void ApplyRollingResistance(b2Body* body, float drag_coef);
};