#pragma once

#include "agent_entity.hpp"
#include <unordered_map>
#include <memory>

void SanityCheckOverlaps(
    const std::unordered_map<int, AgentEntity>& agents
);