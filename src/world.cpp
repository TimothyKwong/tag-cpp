#include "world.hpp"

Box2DWorld::Box2DWorld(
    WorldConfig world_cfg,
    MapConfig map_cfg,
    AgentConfig agent_cfg,
    std::unordered_map<AgentType, ActionConfig> action_cfg
):  
    world_config(world_cfg)
{
    world = std::make_unique<b2World>(b2Vec2(0.0f, 0.0f));
    world->SetContinuousPhysics(true);

    // Attach collision listener
    listener = std::make_unique<CollisionListener>();

    // Attach map
    map_config = std::make_unique<Map>(*world, map_cfg);
    map_config->AttachMapToWorld();

    // Attach agents
    const std::vector<Vec2>& spawns = map_config->FindLegalSpawn(agent_cfg.width, agent_cfg.height);
    agent_config = std::make_unique<Agents>(*world, spawns, agent_cfg);
    agent_config->AttachAgentsToWorld();
    agent_config->AttachActionsToAgents(action_cfg);

    // Attach contact listener
    world->SetContactListener(listener.get());
}

Box2DWorld::~Box2DWorld()
{
    // Destroy things here
}

/**
 * @brief Steps the environment once 
 * 
 * @param discreteActions Discrete actions. 
 * @param timeStep Time step for the simulation
 * @param velocityIterations Number of velocity iterations
 * @param positionIterations Number of position iterations
 */
void
Box2DWorld::step_environment(
    const std::unordered_map<int, AgentTwist>& discreteActions,
    float timeStep,
    int velocityIterations,
    int positionIterations
) {
    agent_config->SetAction(discreteActions, timeStep);

    agent_config->PreStepUpdate(timeStep);

    world->Step(timeStep, velocityIterations, positionIterations);

    agent_config->PostStepUpdate(timeStep);
}

void Box2DWorld::set_using_state_estimation(bool is_estimate)
{
    agent_config->SetUsingStateEstimation(is_estimate);
}

int Box2DWorld::get_transition_dim()
{
    return AgentTransition::kDim;
}

std::unordered_map<int, AgentTransition>
Box2DWorld::get_mdp_transition()
{
    return agent_config->GetAgentTransitions();
}

std::unordered_map<int, std::vector<AgentTransition>>
Box2DWorld::get_visible_transition()
{
    return agent_config->GetAgentVisibleTransitions();
}

std::unordered_map<int, const std::vector<HitInfo>*> 
Box2DWorld::get_agent_sensor_hits()
{
    return agent_config->GetAgentSensorHits();
}

std::unordered_map<int, AgentEntity>&
Box2DWorld::get_agents()
{
    return agent_config->GetAgents();
}

void Box2DWorld::add_agents(
    const AgentConfig& agent_cfg,
    const std::unordered_map<AgentType, ActionConfig>& action_cfg
) {
    // TODO: If new agent_cfg is passed, how do we handle old agent_cfg?
    agent_config->PopulateAgents(agent_cfg);
    agent_config->AttachAgentsToWorld();
    agent_config->AttachActionsToAgents(action_cfg);
}

void Box2DWorld::remove_agents(
    std::vector<int> agents
) {
    agent_config->DepopulateAgents(agents);
}

// TODO: Add changing of 1) Seed 2) Deterministic, Stochastic
void Box2DWorld::reset(
    bool reset_agents,
    bool reset_map
) {
    if (reset_agents) { agent_config->ResetAgents(); }
    if (reset_map) { /* map_config->ResetMap(); */ }
}

std::vector<const ObstacleInfo*> Box2DWorld::get_obstacles()
{
    return map_config->GetObstacles();
}

const Grid& Box2DWorld::get_map()
{
    return map_config->GetMap();
}