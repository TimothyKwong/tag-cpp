#pragma once

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <box2d/box2d.h>

#include "world.hpp"

namespace py = pybind11;

class PyBox2DWorld
{
    public:
    PyBox2DWorld(
        float world_width,
        float world_height,
        float min_velocity,
        float max_velocity,
        int num_good_agents,
        int num_bad_agents,
        float agent_width,
        float agent_height,
        bool is_terminal,
        bool is_dynamic,
        bool does_rotate,
        float init_reward,
        VehicleType kinematics_type,
        std::vector<float> initial_velocity_x,
        std::vector<float> initial_velocity_y,
        std::vector<float> initial_orientation,
        int min_obstacles,
        int max_obstacles,
        std::vector<float> good_actions,
        std::vector<float> bad_actions,
        int action_dim,
        float reward_terminal_good,
        float reward_nonterminal_good,
        float reward_terminal_bad,
        float reward_nonterminal_bad,
        std::optional<unsigned int> seed,
        // Raycast parameters
        int num_rays,
        float spread_radians,
        float max_length,
        std::vector<NoiseType> noise,
        float gaussian_mean,
        float standard_deviation,
        float dropout,
        float quantization,
        float bias
    );
    virtual ~PyBox2DWorld() = default;

    void step_environment(const std::unordered_map<int, AgentTwist>& discreteActions, float dt);
    void reset(bool reset_agents, bool reset_map);

    int get_transition_dim() const;
    std::unordered_map<int, AgentTransition> get_mdp_transition() const;
    std::unordered_map<int, std::vector<AgentTransition>> get_visible_transition() const;
    
    std::unordered_map<int, std::vector<int>> get_occupancy_maps() const;

    std::unordered_map<int, AgentEntity>& get_agents();
    std::unordered_map<int, AgentEntity*> get_agents(AgentType type);
    std::unordered_map<int, std::vector<std::vector<float>>> get_action_spaces();

    void add_agents(const AgentConfig& agent_cfg, const std::unordered_map<AgentType, ActionConfig>& action_cfg);
    void remove_agents(std::vector<int> agents);

    const Grid& get_map();
    std::vector<const ObstacleInfo*> get_obstacles();
    std::unordered_map<int, const std::vector<HitInfo>*> get_agent_sensor_hits();
    
    void set_using_state_estimation(bool is_estimate);
    
    private:
    std::unique_ptr<Box2DWorld> world;
};