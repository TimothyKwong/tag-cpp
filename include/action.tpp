#pragma once

#include "action.hpp"

template <typename AgentEntityT>
void ActionSpace::AttachActionsToAgents(
    std::unordered_map<int, AgentEntityT>& agents,
    const std::unordered_map<AgentType, ActionConfig>& config_map
) {
    // Precompute the action space given the config
    std::unordered_map<AgentType, std::vector<std::vector<float>>> action_space;
    compute_action_space(config_map, action_space);

    // Attach the action space to agents. Skip if already has action space.
    for (auto& [id, agent] : agents) 
    {
        AgentType type = agent.config.type;

        if (!agent.config.action_space.empty()) 
        {
            continue;
        }
        
        auto it = action_space.find(type);
        if (it != action_space.end()) 
        {
            agent.config.action_space = it->second;
        } 
        else 
        {
            throw std::runtime_error("No action space found for agent type");
        }
    }
}