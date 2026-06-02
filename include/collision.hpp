#pragma once

#include "agent_entity.hpp"

#include <box2d/box2d.h>

#include <vector>
#include <set>
#include <stdexcept>

class CollisionListener : public b2ContactListener 
{
    public:
    void BeginContact(b2Contact* contact) override;
    void EndContact(b2Contact* contact) override;
    void PostSolve(b2Contact* contact, const b2ContactImpulse* impulse) override;

    private:
    std::set<std::pair<uintptr_t, uintptr_t>> activeCollisions;

    void HandleCollision(b2Contact* contact);
    bool hasGoodBadCollided(AgentType atype, AgentType btype);
    std::pair<AgentMetadata*, AgentMetadata*> getContactMetadata(b2Contact* contact);

    float computeOverlap(b2Contact* contact);
    float computeAABBOverlap(const b2AABB& aabbA, const b2AABB& aabbB);
};