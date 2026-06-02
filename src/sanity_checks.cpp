#include "sanity_checks.hpp"

void SanityCheckOverlaps(
    const std::unordered_map<int, AgentEntity>& agents
) {
    for (const auto& [id, agent] : agents) 
    {
        AgentType selfType = agent.config.type;

        for (const auto& [otherId, overlap] : agent.metadata->overlaps) 
        {
            auto it = agents.find(otherId);
            AgentType otherType = it->second.config.type;

            if (selfType == otherType) 
            {
                throw std::runtime_error(
                    "Sanity check failed: Agent " + std::to_string(id) +
                    " overlaps with same-type agent " + std::to_string(otherId)
                );
            }
        }
    }
}