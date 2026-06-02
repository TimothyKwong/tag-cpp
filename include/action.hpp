#pragma once

#include "agent_types.hpp"

#include <vector>
#include <memory>
#include <unordered_map>
#include <stdexcept>

enum class ActionType 
{
    DISCRETE,
    CONTINUOUS
};

struct ActionConfig 
{
    ActionType type;

    // For DISCRETE
    std::vector<float> discrete_actions = {};

    // For CONTINUOUS
    float min = 0.0f;
    float max = 0.0f;

    // Common
    int dim;

    static ActionConfig Discrete(const std::vector<float>& actions, int dim) 
    {
        return ActionConfig {
            .type = ActionType::DISCRETE,
            .discrete_actions = actions,
            .dim = dim
        };
    }

    static ActionConfig Continuous(float min, float max, int dim) 
    {
        return ActionConfig {
            .type = ActionType::CONTINUOUS,
            .min = min,
            .max = max,
            .dim = dim
        };
    }
};

namespace ActionSpace
{
    template<typename AgentEntityT>
    void AttachActionsToAgents(
        std::unordered_map<int, AgentEntityT>& agents,
        const std::unordered_map<AgentType, ActionConfig>& config_map
    );
    
    void compute_action_space(
        const std::unordered_map<AgentType, ActionConfig>& config_map, 
        std::unordered_map<AgentType, std::vector<std::vector<float>>>& action_space
    );
    
    namespace detail 
    {
        void compute_cartesian_product_repeat(
            const std::vector<float>& actions,
            int repeat,
            std::vector<std::vector<float>>& out
        );

        void compute_cartesian_product(
            const std::vector<std::vector<float>>& actions,
            std::vector<float>& current,
            size_t depth,
            std::vector<std::vector<float>>& out
        );
    }
};

#include "action.tpp"