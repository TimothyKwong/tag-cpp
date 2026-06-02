#include "collision.hpp"

void CollisionListener::BeginContact(
    b2Contact* contact
) {
    if (!contact) return;

    auto [agentA, agentB] = getContactMetadata(contact);
    if (!agentA || !agentB) return; // skip non-agent collisions

    int idA = agentA->id;
    int idB = agentB->id;
    auto pair = std::minmax(idA, idB);

    if (activeCollisions.count(pair)) return;
    activeCollisions.insert(pair);
}

void CollisionListener::EndContact(
    b2Contact* contact
) {
    if (!contact) return;

    auto [agentA, agentB] = getContactMetadata(contact);
    if (!agentA || !agentB) return; // skip non-agent collisions

    int idA = agentA->id;
    int idB = agentB->id;
    auto pair = std::minmax(idA, idB);

    activeCollisions.erase(pair);
}

void CollisionListener::PostSolve(
    b2Contact* contact, 
    const b2ContactImpulse* impulse
) {
    HandleCollision(contact);
}

/**
 * @brief Handle collision between two agents. 
 *        The function checks if the collision is between a good and a bad agent,
 *        and marks the agents as terminal if so.
 * 
 * @param contact The contact object containing information about the collision.
 * 
 * @return void
 * 
 * @note This function assumes that the user data of the bodies involved in the contact
 *       is of type `AgentInfo*`. It retrieves the agent information from the bodies,
 *       checks their types, and marks them as terminal if one is good and the other is bad.
 * 
 * @note This function does not handle the case where both agents are static or dynamic.
 *       It assumes that at least one of the agents is dynamic.
 *       If both agents are static, the collision is ignored.
 *       If one agent is static and the other is dynamic, the collision is ignored.
 *       If both agents are dynamic, the collision is processed.
 *       If both agents are good or both are bad, the collision is ignored.
 *       If one agent is good and the other is bad, the good agent is marked as terminal.
 *       If both agents are good or both are bad, the collision is ignored. 
 * 
 * @note This function is called when a contact begins, and it is expected to be used
 *       in a Box2D simulation where agents are represented as bodies in the physics world.
 *       It is part of a collision listener that processes contacts between bodies.
 */
void CollisionListener::HandleCollision(
    b2Contact* contact
) {
    auto [agentA, agentB] = getContactMetadata(contact);
    if (!agentA || !agentB) return; // skip non-agent collisions

    if (hasGoodBadCollided(agentA->type, agentB->type)) 
    {
        float overlap = computeOverlap(contact);

        agentA->is_terminal = true;
        agentA->overlaps[agentB->id] = overlap;

        agentB->is_terminal = true;
        agentB->overlaps[agentA->id] = overlap;
    }
}

std::pair<AgentMetadata*, AgentMetadata*>
CollisionListener::getContactMetadata(
    b2Contact* contact
) {
    auto* bodyA = contact->GetFixtureA()->GetBody();
    auto* bodyB = contact->GetFixtureB()->GetBody();

    auto* agentA = reinterpret_cast<AgentMetadata*>(bodyA->GetUserData().pointer);
    auto* agentB = reinterpret_cast<AgentMetadata*>(bodyB->GetUserData().pointer);

    return {agentA, agentB};
}

bool CollisionListener::hasGoodBadCollided(
    AgentType typeA,
    AgentType typeB
) {
    return (
        (typeA == AgentType::GOOD && typeB == AgentType::BAD) ||
        (typeA == AgentType::BAD && typeB == AgentType::GOOD)
    );
}

float CollisionListener::computeOverlap(
    b2Contact* contact
) {
    b2Fixture* fixtureA = contact->GetFixtureA();
    b2Fixture* fixtureB = contact->GetFixtureB();
    assert(fixtureA && fixtureB);

    b2Shape* shapeA = fixtureA->GetShape();
    b2Shape* shapeB = fixtureB->GetShape();
    assert(shapeA && shapeB);

    b2Body* bodyA = fixtureA->GetBody();
    b2Body* bodyB = fixtureB->GetBody();
    assert(bodyA && bodyB);

    const b2Transform& xfA = bodyA->GetTransform();
    const b2Transform& xfB = bodyB->GetTransform();

    b2AABB aabbA, aabbB;

    shapeA->ComputeAABB(&aabbA, xfA, 0);
    shapeB->ComputeAABB(&aabbB, xfB, 0);

    return computeAABBOverlap(aabbA, aabbB);
}

float CollisionListener::computeAABBOverlap(
    const b2AABB& aabbA, 
    const b2AABB& aabbB
) {
    const b2Vec2 lower = {
        std::max(aabbA.lowerBound.x, aabbB.lowerBound.x),
        std::max(aabbA.lowerBound.y, aabbB.lowerBound.y)
    };
    const b2Vec2 upper = {
        std::min(aabbA.upperBound.x, aabbB.upperBound.x),
        std::min(aabbA.upperBound.y, aabbB.upperBound.y)
    };

    // Early out if no 2-overlap intersection
    if (upper.x <= lower.x || upper.y <= lower.y) { return 0.0f; }

    const float intersectArea = (upper.x - lower.x) * (upper.y - lower.y);

    const float areaA = std::max(
        std::abs(aabbA.upperBound.x - aabbA.lowerBound.x) *
        std::abs(aabbA.upperBound.y - aabbA.lowerBound.y), 
        0.0f
    );

    const float areaB = std::max(
        std::abs(aabbB.upperBound.x - aabbB.lowerBound.x) *
        std::abs(aabbB.upperBound.y - aabbB.lowerBound.y), 
        0.0f
    );

    constexpr float MIN_AREA = 0.0f;
    if (areaA < MIN_AREA || areaB < MIN_AREA) { return 0.0f; }

    const float overlap = std::min(
        (intersectArea / areaA) * 100.0f,
        (intersectArea / areaB) * 100.0f
    );

    return overlap;
}