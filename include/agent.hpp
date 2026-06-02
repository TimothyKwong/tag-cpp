#pragma once

#include "math_types.hpp"
#include "agent_types.hpp"
#include "agent_entity.hpp"
#include "action.hpp"
#include "reward.hpp"
#include "map.hpp"
#include "random_engine.hpp"
#include "sensor_noise_estimator.hpp"
#include "system_sensors.hpp"
#include "simple_icp2d.hpp"
#include "kalman_filter.hpp"
#include "kalman_filter_extended.hpp"

#include <box2d/box2d.h>

#include <random>
#include <vector>
#include <algorithm>
#include <memory>
#include <unordered_map>
#include <unordered_set>

#include <sstream>
#include <stdexcept>

struct AgentConfig 
{
    int num_good_agents;
    int num_bad_agents;

    float width; 
    float height;

    bool is_terminal;
    bool is_dynamic;
    bool does_rotate;

    VehicleType type;

    // Initial velocity conditions
    float min_velocity;
    float max_velocity;
    std::vector<float> vx0;
    std::vector<float> vy0;
    std::vector<float> theta0; // Orientation
    
    // Environmental reward
    float r0;
    RewardConfig& reward_cfg;

    // Raycast parameters
    RaycastParams& params;

    // Noise model for raycast sensor
    std::shared_ptr<SensorNoiseModel> noise_model;

    // Occupancy grid
    float cell_size;
    int cells_per_axis;

    RandomEngine rng;

    AgentConfig(
        int num_good_agents,
        int num_bad_agents,
        float width, 
        float height,
        bool is_terminal,
        bool is_dynamic,
        bool does_rotate,
        VehicleType type,
        float min_velocity,
        float max_velocity,
        const std::vector<float>& vx0,
        const std::vector<float>& vy0,
        const std::vector<float>& theta0,
        float r0,
        RewardConfig& reward_cfg,
        RandomEngine rng,
        RaycastParams& params,
        std::shared_ptr<SensorNoiseModel> noise_model,
        float cell_size,
        int cells_per_axis
    ) : num_good_agents(num_good_agents),
        num_bad_agents(num_bad_agents),
        width(width),
        height(height),
        is_terminal(is_terminal),
        is_dynamic(is_dynamic),
        does_rotate(does_rotate),
        type(type),
        min_velocity(min_velocity),
        max_velocity(max_velocity),
        vx0(vx0),
        vy0(vy0),
        theta0(theta0),
        r0(r0),
        reward_cfg(reward_cfg),
        rng(rng),
        params(params),
        noise_model(noise_model),
        cell_size(cell_size),
        cells_per_axis(cells_per_axis)
    {}
};

class Agents
{
    public:
    Agents(
        b2World& world, 
        const std::vector<Vec2>& candidate_positions,
        AgentConfig agent_cfg
    );
    virtual ~Agents();

    void AttachAgentsToWorld();
    void AttachActionsToAgents(std::unordered_map<AgentType, ActionConfig> config_map);
    void ResetAgents();

    void PopulateAgents(AgentConfig agent_cfg);
    void DepopulateAgents(std::vector<int> agent_ids);
    
    void SetAction(
        const std::unordered_map<int, AgentTwist>& actions,
        float timestep
    );

    std::unordered_map<int, AgentEntity>& GetAgents();
    std::unordered_map<int, AgentTransition> GetAgentTransitions() const;
    std::unordered_map<int, std::vector<AgentTransition>> GetAgentVisibleTransitions();
    std::unordered_map<int, const std::vector<HitInfo>*> GetAgentSensorHits();

    void PreStepUpdate(float timestep);
    void PostStepUpdate(float timestep);
    void UpdateState();
    void UpdateReward();
    void ResetTerminal();
    void ResetMetadata();
    void UpdateTerminal();
    void UpdateSensor();
    void UpdateOccupancyMap();
    void CorrectStateEstimator(float timestep);

    void SetUsingStateEstimation(bool is_estimate);

    private:
    const unsigned int n_samples = 15;
    std::unordered_map<int, AgentEntity> owned_agents;
    std::unordered_set<int> used_ids;
    const std::vector<Vec2>& candidate_positions;

    b2World& world;
    AgentConfig config;
    DefaultRewardSystem reward_system;

    void SetBody(AgentEntity& entity);
    std::unique_ptr<VehicleKinematics> SetKinematicsModel(
        VehicleType type, 
        const DynamicsCoefficients& physics, 
        float min_vel, 
        float max_vel
    );
};
