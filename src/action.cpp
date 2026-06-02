#include "action.hpp"

void ActionSpace::compute_action_space(
    const std::unordered_map<AgentType, ActionConfig>& config_map, 
    std::unordered_map<AgentType, std::vector<std::vector<float>>>& action_space
) {
    for (const auto& [type, config] : config_map) 
    {
        if (config.type == ActionType::DISCRETE) 
        {
            std::vector<std::vector<float>> combinations;
            detail::compute_cartesian_product_repeat(
                config.discrete_actions, 
                config.dim, 
                combinations
            );
            action_space[type] = std::move(combinations);
        } 
        else 
        {
            throw std::logic_error("Continuous action spaces not implemented yet");
        }
    }
}

void ActionSpace::detail::compute_cartesian_product_repeat(
    const std::vector<float>& actions,
    int repeat,
    std::vector<std::vector<float>>& out
) {
    std::vector<std::vector<float>> repeated_actions(repeat, actions);
    std::vector<float> current;
    compute_cartesian_product(repeated_actions, current, 0, out);
}

void ActionSpace::detail::compute_cartesian_product(
    const std::vector<std::vector<float>>& actions,
    std::vector<float>& current,
    size_t depth,
    std::vector<std::vector<float>>& out
) {
    if (depth == actions.size()) 
    {
        out.push_back(current);
        return;
    }

    for (float val : actions[depth]) 
    {
        current.push_back(val);
        compute_cartesian_product(actions, current, depth + 1, out);
        current.pop_back();
    }
}