#pragma once

#include "utils.hpp"
#include "agent_types.hpp"
#include "vehicle_kinematics.hpp"
#include "raycast.hpp"
#include "state_estimator.hpp"
#include "occupancy.hpp"
#include "system_sensors.hpp"

#include <box2d/box2d.h>

#include <vector>

class AgentEntity; // Forward declaration

struct AgentMetadata
{
    int id;
    AgentType type;
    bool is_terminal = false;
    std::unordered_map<int, float> overlaps = {};
    AgentEntity* owner = nullptr;

    AgentMetadata(int id, AgentType type): id(id), type(type) {}
};

struct AgentProfile
{
    int id;
    AgentType type;
    bool is_dynamic;
    bool does_rotate;
    float width;
    float height;
    std::vector<std::vector<float>> action_space = {};
    float wheelbase;

    AgentProfile(
        int id,
        AgentType type,
        bool is_dynamic,
        bool does_rotate,
        float width,
        float height,
        float wheelbase
    ):  id(id),
        type(type),
        is_dynamic(is_dynamic),
        does_rotate(does_rotate),
        width(width),
        height(height),
        wheelbase(wheelbase)
    {}
};

struct AgentState 
{
    AgentTrueState gt;
    FixedSizeStack<AgentBeliefState> belief;

    bool is_terminal = false;
    float reward = 0.0f;

    // Should be inside metadata, not agentstate
    FixedSizeStack<std::vector<HitInfo>> raycast_history;

    AgentState(
        float reward,
        bool terminal,
        AgentTrueState& true_state,
        AgentBeliefState& belief_state,
        size_t belief_max_size = 3,
        size_t raycast_max_size = 1
    ):  is_terminal(terminal),
        reward(reward),
        gt(true_state),
        belief(belief_max_size),
        raycast_history(raycast_max_size)
    {
        belief.push(belief_state);
    }
};

struct AgentPhysics
{
    b2Body* body = nullptr;
    bool is_body_in_world = false;
};

struct AgentEntity
{
    AgentProfile config;
    AgentState state;
    AgentPhysics physics;

    using AgentKinematics = std::unique_ptr<VehicleKinematics>;
    using AgentMetadata = std::unique_ptr<AgentMetadata>;
    using AgentStateEstimator = std::unique_ptr<StateEstimator>;
    using AgentOccupancyMap = std::unique_ptr<OnlineLocalOccupancyMap>;
    using AgentSensors = std::unique_ptr<SystemSensors>;

    AgentKinematics kinematics;
    AgentMetadata metadata;
    AgentStateEstimator estimator;
    AgentOccupancyMap occupancy;
    AgentSensors sensors;

    ThrottleForceModel throttler;

    AgentEntity(
        const AgentProfile& config,
        const AgentState& state,
        AgentKinematics kinematics,
        AgentMetadata metadata,
        AgentSensors sensors = nullptr,
        AgentStateEstimator estimator = nullptr,
        AgentOccupancyMap occupancy = nullptr,
        ThrottleForceModel throttle = ThrottleForceModel(),
        bool with_stateestimation = true
    ):  config(config),
        state(state),
        kinematics(std::move(kinematics)),
        metadata(std::move(metadata)),
        sensors(std::move(sensors)),
        estimator(std::move(estimator)),
        occupancy(std::move(occupancy)),
        throttler(throttle),
        is_estimate(with_stateestimation)
    {}

    void SetStatePosition(float px, float py);
    void SetStateVelocity(float vx, float vy);
    void SetAngularVelocity(float vx, float vy, float vz);
    void SetBodyPosition(float x, float y);
    void SetBodyVelocity(float x, float y);
    void SetBodyVelocity(float dx, float dy, float dt);
    void SetBodyAngularVelocity(float dw);
    void SetStateReward(float r);
    void SetAction(AgentTwist actions, float timestep);

    void UpdateOccupancyMap();

    bool IsUsingStateEstimation() const;
    void SetUsingStateEstimation(bool is_estimate);

    AgentTransition GetParameters(bool get_estimated) const;

private:
    bool is_estimate; // State estimation used
};