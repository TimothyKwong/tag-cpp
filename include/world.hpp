#pragma once

#include "world_types.hpp"
#include "agent.hpp"
#include "agent_types.hpp"
#include "collision.hpp"
#include "reward.hpp"
#include "action.hpp"
#include "map.hpp"
#include "random_engine.hpp"

#include "raycast.hpp"
#include "sensor_noise.hpp"

#include <box2d/box2d.h>

#include <vector>
#include <tuple>
#include <unordered_map>

class Box2DWorld
{
    public:
    Box2DWorld(
        WorldConfig world_cfg,
        MapConfig map_cfg,
        AgentConfig agent_cfg,
        std::unordered_map<AgentType, ActionConfig> action_cfg
    );
    virtual ~Box2DWorld();

    void step_environment(
        const std::unordered_map<int, AgentTwist>& discreteActions,
        float timeStep,
        int velocityIterations = 10,
        int positionIterations = 5
    );

    // Utility
    static int get_transition_dim();

    // Agent accessors
    std::unordered_map<int, AgentEntity>& get_agents();
    void add_agents(const AgentConfig& agent_cfg, const std::unordered_map<AgentType, ActionConfig>& action_cfg);
    void remove_agents(std::vector<int> agents);

    // State and Transitions
    std::unordered_map<int, AgentTransition> get_mdp_transition();
    std::unordered_map<int, std::vector<AgentTransition>> get_visible_transition();
    std::unordered_map<int, const std::vector<HitInfo>*> get_agent_sensor_hits();

    // Map and Obstacles
    const Grid& get_map();
    std::vector<const ObstacleInfo*> get_obstacles();

    // State estimation
    void set_using_state_estimation(bool is_estimate);

    // Reset
    void reset(bool reset_agents, bool reset_map);

    private:
    WorldConfig world_config;
    std::unique_ptr<Map> map_config;
    std::unique_ptr<Agents> agent_config;
    std::unique_ptr<CollisionListener> listener;
    std::unique_ptr<RayCastCallback> raycast_cb;
    std::unique_ptr<b2World> world;
};