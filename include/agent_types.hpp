#pragma once

#include "math_types.hpp"
#include <box2d/box2d.h>
#include <cmath>

enum class AgentType : int
{
    GOOD = 0,
    BAD
};

// More explicit Vec3
struct AgentTwist 
{
    float vx;
    float vy;
    float omega;

    AgentTwist(float vx_ = 0.0f, float vy_ = 0.0f, float omega_ = 0.0f):
        vx(vx_), vy(vy_), omega(omega_)
    {}

    operator Vec3() const {
        return Vec3{vx, vy, omega};
    }
};

struct AgentTransition
{
    int id;             // agent ID
    float px;           // world position x
    float py;           // world position y
    float omega;        // world angle (rads)
    float vx;           // world linear velocity x
    float vy;           // world linear velocity y
    float wz;           // world angular velocity (yaw)
    float type;         // agent type (enum cast to float)
    float reward;       // reinforcement learning signal
    bool  is_terminal;  // end-of-episode flag

    static constexpr int kDim = 9; // Dim value excludes agent ID
};

struct AgentBeliefState
{
    public:
    Vec2 position;
    float orientation;
    Vec2 velocity;
    Vec3 angular_velocity;

    Vec3  mu{0.0f, 0.0f, 0.0f}; // Mean: [x, y, theta]
    Mat3x3 P{1.0f};             // Covariance matrix (3x3)

    AgentBeliefState(
        float position_x,
        float position_y,
        float orientation,
        float velocity_x,
        float velocity_y,
        float angular_vx,
        float angular_vy,
        float angular_vz
    ) : position(position_x, position_y),
        orientation(orientation),
        velocity(velocity_x, velocity_y),
        angular_velocity(angular_vx, angular_vy, angular_vz)
    {}

    AgentBeliefState(
        const AgentBeliefState& state
    ) : position(state.position),
        orientation(state.orientation),
        velocity(state.velocity),
        angular_velocity(state.angular_velocity),
        mu(state.mu),
        P(state.P)
    {}

    AgentBeliefState& operator=(const AgentBeliefState& other) 
    {
        if (this != &other) {
            position = other.position;
            orientation = other.orientation;
            velocity = other.velocity;
            angular_velocity = other.angular_velocity;
            mu = other.mu;
            P = other.P;
        }
        return *this;
    }
};

struct AgentTrueState
{
    Vec2 position;
    float orientation;
    Vec2 velocity;
    Vec3 angular_velocity;

    AgentTrueState(
        float position_x = 0.0f,
        float position_y = 0.0f,
        float orientation = 0.0f,
        float velocity_x = 0.0f,
        float velocity_y = 0.0f,
        float angular_vx = 0.0f,
        float angular_vy = 0.0f,
        float angular_vz = 0.0f
    ) : position(position_x, position_y),
        orientation(orientation),
        velocity(velocity_x, velocity_y),
        angular_velocity(angular_vx, angular_vy, angular_vz)
    {}
};

struct ThrottleForceModel 
{
    enum class AccelMode 
    {
        Linear,
        Quadratic
    };

    float timeToReachSpeed;
    AccelMode mode;

    ThrottleForceModel(
        float timeToReachSpeed_ = 0.5f,
        AccelMode mode_ = AccelMode::Linear
    ) : timeToReachSpeed(timeToReachSpeed_), 
        mode(mode_) 
    {}

    void ApplyAcceleration(
        b2Body* body, 
        const b2Vec2& desiredVelocity, 
        float dt
    )   const {
        float desiredSpeed = desiredVelocity.Length();

        float angle = body->GetAngle();
        b2Vec2 heading(std::cos(angle), std::sin(angle));
        heading.Normalize();

        float currentSpeed = b2Dot(body->GetLinearVelocity(), heading);
        float accel = 0.0f;

        switch (mode) 
        {
            case AccelMode::Linear: {
                accel = (desiredSpeed - currentSpeed) / timeToReachSpeed;
                break;
            }

            case AccelMode::Quadratic: {
                float diff = desiredSpeed - currentSpeed;
                accel = (diff * diff) / (timeToReachSpeed * desiredSpeed);
                accel = (diff < 0 ? -accel : accel);
                break;
            }
        }

        // Apply the force
        b2Vec2 force = accel * body->GetMass() * heading;
        body->ApplyForceToCenter(force, true);
    }
};