#pragma once

#include "math_types.hpp"
#include "agent_types.hpp"
#include "vehicle_physics.hpp"
#include "vehicle_physics_omni.hpp"

#include <box2d/box2d.h>
#include <Eigen/Dense>

#include <cmath>
#include <tuple>
#include <memory>
#include <algorithm>

enum class VehicleType
{ 
    OMNI
};

class VehicleKinematics 
{
    public:
    std::unique_ptr<VehiclePhysics> physics;

    VehicleKinematics(std::unique_ptr<VehiclePhysics> phy, float min_vel, float max_vel)
        : physics(std::move(phy)), min_velocity(min_vel), max_velocity(max_vel) {}
    virtual ~VehicleKinematics() = default;

    virtual void ComputeVelocity(AgentTwist& twist) = 0;

    protected:
    float min_velocity;
    float max_velocity;

    void SetVelocity(AgentTwist& twist, const Vec3& vel) 
    {
        twist.vx = vel.x;
        twist.vy = vel.y;
        twist.omega = vel.z;
    }

    void CumulateVelocity(AgentTwist& twist, const Vec3& vel) 
    {
        twist.vx += vel.x;
        twist.vy += vel.y;
        twist.omega += vel.z;
    }

    void ApplyConstraints(AgentTwist& vel) 
    {
        vel.vx = std::max(min_velocity, std::min(max_velocity, vel.vx));
        vel.vy = std::max(min_velocity, std::min(max_velocity, vel.vy));
        vel.omega = std::max(min_velocity, std::min(max_velocity, vel.omega));
    }
};

class OmniKinematics : public VehicleKinematics 
{
public:
    const VehicleType type = VehicleType::OMNI;

    OmniKinematics(std::unique_ptr<VehiclePhysics> phy, float min_vel, float max_vel)
        : VehicleKinematics(std::move(phy), min_vel, max_vel) {}

    void ComputeVelocity(AgentTwist& twist) override 
    {
        Eigen::Matrix2f R;
        float c = std::cos(twist.omega);
        float s = std::sin(twist.omega);
        R << c, -s,
             s,  c;

        Eigen::Vector2f v_local(twist.vx, twist.vy);
        Eigen::Vector2f v_world = R * v_local;

        // mutate twist in-place
        Vec3 vel{v_world.x(), v_world.y(), twist.omega};

        CumulateVelocity(twist, vel);
        ApplyConstraints(twist);
    }
};
