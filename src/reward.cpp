#include "reward.hpp"

DefaultRewardSystem::DefaultRewardSystem(
    const RewardConfig& r_cfg
) : reward_cfg(r_cfg)
{
    // Initialize here
}

std::unordered_map<int, float> DefaultRewardSystem::compute_reward(
    const std::unordered_map<int, AgentEntity>& agents
) {
    SanityCheckOverlaps(agents);

    std::unordered_map<int, float> rewards = {};

    for (const auto& [id, agent] : agents)
    {
        const auto& config = reward_cfg.get(agent.config.type);

        if (!agent.state.is_terminal) {
            rewards[id] = config.reward_if_not_terminal;
        } else {
            auto terminal_rewards = compute_terminal_reward(agent, agents);
            rewards.insert(terminal_rewards.begin(), terminal_rewards.end());
        }
    }

    return rewards;
}

// This ignores the terminal rewards set by user
// Limitation: If two bad agents overlap with good agent 
// with insufficient funds for exchange, the first bad
// agent will obtain all remaining rewards.
std::unordered_map<int, float> DefaultRewardSystem::compute_terminal_reward(
    const AgentEntity& egoagent,
    const std::unordered_map<int, AgentEntity>& agents
) {
    std::unordered_map<int, float> rewards = {};
    if (egoagent.config.type != AgentType::GOOD) return rewards;

    float pool = egoagent.state.reward;
    const auto& overlaps = egoagent.metadata->overlaps;

    for (const auto& [taker_id, overlap] : overlaps) 
    {
        auto& taker = agents.at(taker_id);
        if (taker.config.type != AgentType::BAD) continue;

        // Take as much as possible from the GOOD agent's pool
        float share = equation.compute_exchange(
            equation.compute_default(overlap), 
            taker.state.reward, 
            pool
        );

        rewards[taker_id] += share;
        rewards[egoagent.config.id] -= share;
        pool -= share;
    }

    return rewards;
}