#include "agent.hpp"

Agents::Agents(
    b2World& world, 
    const std::vector<Vec2>& candidate_positions,
    AgentConfig agent_cfg
): 
    world(world),
    candidate_positions(candidate_positions),
    reward_system(DefaultRewardSystem(agent_cfg.reward_cfg)),
    config(std::move(agent_cfg))
{
    this->PopulateAgents(config);
}

Agents::~Agents()
{
    this->owned_agents.clear();
}

void Agents::AttachAgentsToWorld() 
{
    for (auto& [id, agent] : this->owned_agents)
    {
        if (!agent.physics.is_body_in_world) 
        {
            agent.physics.is_body_in_world = true;
            SetBody(agent);
        }
    }
}

void Agents::AttachActionsToAgents(
    std::unordered_map<AgentType, ActionConfig> config_map
) {
    ActionSpace::AttachActionsToAgents(this->owned_agents, config_map);
}

void Agents::PopulateAgents(
    AgentConfig agent_cfg
) {
    int total_agents = agent_cfg.num_good_agents + agent_cfg.num_bad_agents;

    auto sampleID = agent_cfg.rng.randint(1000, 9999);

    std::vector<Vec2> shuffled_positions = this->candidate_positions;
    std::shuffle(shuffled_positions.begin(), shuffled_positions.end(), agent_cfg.rng.get_generator());
    size_t shuffle_idx = 0;

    for (int i = 0; i < total_agents; ++i) 
    {
        // Initialize agent type
        AgentType agent_type = (i < agent_cfg.num_good_agents) ? AgentType::GOOD : AgentType::BAD;

        // Initialize identification
        int unique_part;
        do { unique_part = sampleID(); } while (used_ids.count(unique_part) != 0);
        used_ids.insert(unique_part);

        //  Add 0 at beginning of ID for good, and 1 for bad.
        //  unique_id = 0 * 10000 + 1000 =  1000
        //  unique_id = 1 * 10000 + 1000 = 11000
        int unique_id = static_cast<int>(agent_type) * 10000 + unique_part;

        // Sample starting location
        const Vec2& p = shuffled_positions[shuffle_idx++];

        // Initialize velocity
        float vx = (i < agent_cfg.vx0.size()) ? agent_cfg.vx0[i] : 0.0f;
        float vy = (i < agent_cfg.vy0.size()) ? agent_cfg.vy0[i] : 0.0f;
        float theta = (i < agent_cfg.theta0.size()) ? agent_cfg.theta0[i] : 0.0f;

        // Initialize states
        AgentTrueState trueState(p.x, p.y, theta, vx, vy);
        AgentBeliefState beliefState(p.x, p.y, theta, vx, vy, 0.0f, 0.0f, 0.0f);

        // Assume wheelbase is the same as width
        float wheelbase = agent_cfg.width;

        AgentProfile profile(
            unique_id, 
            agent_type,
            agent_cfg.is_dynamic,
            agent_cfg.does_rotate,
            agent_cfg.width,
            agent_cfg.height,
            wheelbase
        );

        AgentState state(
            agent_cfg.r0,
            agent_cfg.is_terminal,
            trueState,
            beliefState
        );

        auto kinematics = SetKinematicsModel(
            agent_cfg.type, DynamicsCoefficients(), agent_cfg.min_velocity, agent_cfg.max_velocity
        );

        auto estimator = std::make_unique<ExtendedKalmanFilter>();
        auto occupancy = std::make_unique<OnlineLocalOccupancyMap>(
            agent_cfg.cells_per_axis, agent_cfg.cells_per_axis,
            agent_cfg.cell_size,
            p.x, p.y
        );

        auto collision_metadata = std::make_unique<AgentMetadata>(
            unique_id, agent_type
        );
        
        // Initialize sensors
        auto raycast = std::make_unique<RayCastCallback>(
            &world, agent_cfg.cell_size, agent_cfg.params, agent_cfg.noise_model
        );
        auto sensors = std::make_unique<SystemSensors>(
            std::move(raycast)
        );

        AgentEntity agent(
            profile,
            state,
            std::move(kinematics),
            std::move(collision_metadata),
            std::move(sensors),
            std::move(estimator),
            std::move(occupancy)
        );

        auto [it, success] = this->owned_agents.emplace(unique_id, std::move(agent));

        // Dirty fix: Assign owner pointer after move
        AgentEntity& stored_agent = it->second;
        stored_agent.metadata->owner = &stored_agent;
    }
}

void Agents::DepopulateAgents(
    std::vector<int> agent_ids
) {
    // Remove from world and owned_agents
    for (const auto& id : agent_ids)
    {
        auto it = this->owned_agents.find(id);
        if (it != this->owned_agents.end()) 
        {
            this->owned_agents.erase(it); 
        }
    }
}

// Assign each agent their respective action
void Agents::SetAction(
    const std::unordered_map<int, AgentTwist>& actions,
    float timestep
) {
    for (const auto& [id, action] : actions) 
    {
        auto it = owned_agents.find(id);

        if (it == owned_agents.end()) 
        {
            throw std::invalid_argument("Missing action for agent: " + std::to_string(id));
        } 

        it->second.SetAction(action, timestep);
    }
}

void Agents::ResetAgents() 
{
    assert(this->owned_agents.size() <= this->candidate_positions.size());

    std::vector<Vec2> shuffled_positions(this->candidate_positions.begin(), this->candidate_positions.end());
    std::shuffle(shuffled_positions.begin(), shuffled_positions.end(), config.rng.get_generator());
    unsigned int shuffle_idx = 0;

    for (auto& [id, agent] : this->owned_agents) 
    {
        Vec2 pos = shuffled_positions[shuffle_idx++];

        agent.state.reward = 0.0f;
        agent.state.is_terminal = false;

        agent.SetStatePosition(pos.x, pos.y);
        agent.SetStateVelocity(0.0f, 0.0f);
        agent.SetAngularVelocity(0.0f, 0.0f, 0.0f);

        agent.SetBodyPosition(pos.x, pos.y);
        agent.SetBodyVelocity(0.0f, 0.0f);
        agent.SetBodyAngularVelocity(0.0f);
    }
}

void Agents::PreStepUpdate(float timestep)
{
    this->ResetMetadata();
    
    this->ResetTerminal();
}

void Agents::PostStepUpdate(float timestep)
{
    this->UpdateState();
    
    // Update terminal state *before* computing reward.
    // This is necessary because reward functions may rely on `state.is_terminal`
    // and `state.collision_overlap` to assign penalties or bonuses. If we delay
    // terminal updates until after reward computation, the reward will reflect
    // outdated or incorrect agent states from the previous frame.
    this->UpdateTerminal();

    this->UpdateReward();

    this->UpdateSensor();

    this->CorrectStateEstimator(timestep);

    this->UpdateOccupancyMap();
}

std::unordered_map<int, AgentTransition>
Agents::GetAgentTransitions() const
{
    std::unordered_map<int, AgentTransition> params;

    for (const auto& [id, agent] : this->owned_agents)
    {
        params[id] = agent.GetParameters(agent.IsUsingStateEstimation());
    }

    return params;
}

std::unordered_map<int, std::vector<AgentTransition>>
Agents::GetAgentVisibleTransitions()
{
    std::unordered_map<int, std::vector<AgentTransition>> params;

    for (const auto& [id, agent] : this->owned_agents)
    {
        std::vector<AgentTransition> dynamic_transitions = {};
        const auto& occupancy_grid = agent.occupancy->GetGrid();
        
        for (const auto& cell : occupancy_grid.occupancy)
        {
            if (cell.type != CellType::Dynamic) continue;
            if (cell.collision_ptr == 0) continue;

            // Retrieve visible agent transitions through collision metadata
            AgentEntity* ptr = reinterpret_cast<AgentMetadata*>(cell.collision_ptr)->owner;
            const auto& agent_params = ptr->GetParameters(false);
            dynamic_transitions.push_back(agent_params);
        }

        // Add transition of egoagent
        const auto& egoagent_params = agent.GetParameters(agent.IsUsingStateEstimation());
        dynamic_transitions.push_back(egoagent_params);

        params[id] = dynamic_transitions;
    }
    
    return params;
}

std::unordered_map<int, const std::vector<HitInfo>*> 
Agents::GetAgentSensorHits()
{
    std::unordered_map<int, const std::vector<HitInfo>*> result;

    for (const auto& [id, agent] : this->owned_agents)
    {
        if (agent.sensors) 
        {
            result[id] = &(agent.sensors->GetSensor<RayCastCallback>()->GetHits());
        }
    }

    return result;
}

std::unordered_map<int, AgentEntity>& Agents::GetAgents() 
{
    return this->owned_agents;
}

void Agents::UpdateState()
{
    for (auto& [id, agent] : this->owned_agents)
    {
        const b2Vec2& pos = agent.physics.body->GetPosition();
        agent.SetStatePosition(pos.x, pos.y);

        const b2Vec2& vel = agent.physics.body->GetLinearVelocity();
        agent.SetStateVelocity(vel.x, vel.y);

        float omega = agent.physics.body->GetAngularVelocity();
        agent.SetAngularVelocity(0.0f, 0.0f, omega);
    }
}

void Agents::UpdateReward()
{
    auto reward = reward_system.compute_reward(this->owned_agents);
    
    for (auto& [id, agent] : this->owned_agents)
    {
        agent.SetStateReward(reward[id]);
    }
}

void Agents::ResetMetadata()
{
    for (auto& [id, agent] : this->owned_agents)
    {
        agent.metadata->is_terminal = false;
        agent.metadata->overlaps.clear();
    }
}

void Agents::ResetTerminal()
{
    // This clears any stale values from the previous step for agents
    // that did not experience a collision in the current frame.
    for (auto& [id, agent] : this->owned_agents)
    {
        agent.state.is_terminal = false;
    }
}

void Agents::UpdateTerminal()
{
    for (auto& [id, agent] : this->owned_agents)
    {
        agent.state.is_terminal = agent.metadata->is_terminal;
    }
}

void Agents::UpdateSensor()
{
    for (auto& [id, agent] : this->owned_agents)
    {
        agent.sensors->Update(
            agent.physics.body->GetPosition(),
            agent.physics.body->GetAngle(),
            agent.physics.body
        );
    }
}

void Agents::UpdateOccupancyMap()
{
    for (auto& [id, agent] : this->owned_agents)
    {
        agent.UpdateOccupancyMap();
    }
}

void Agents::CorrectStateEstimator(float timestep)
{
    ICP2D icp;

    for (auto& [id, agent] : this->owned_agents)
    {
        if (!agent.estimator) throw std::runtime_error("Agent estimator deinitialized.");
        if (!agent.sensors)   throw std::runtime_error("Agent sensor deinitialized.");

        const auto& current_hits = agent.sensors->GetSensor<RayCastCallback>()->GetHits();
        agent.state.raycast_history.push(current_hits);

        // Here we need to transform the global raycast hits
        // to a point cloud in the global frame of the agent.
        // This is done by converting each hit to a point.
        // The ICP algorithm will then align these points
        // with the previous scan points.
        // Dead reckoning on first guess of pose change?
        if(current_hits.empty() || agent.state.raycast_history.size() < 2) { continue; }
        ICP2D::Cloud current_scan = icp.hits_to_points(current_hits);
        ICP2D::Cloud last_scan = icp.hits_to_points(*&agent.state.raycast_history[1]);

        auto icp_result = icp.align(last_scan, current_scan);
        Eigen::Matrix3f T_rel = icp_result.transform; // 2D homogeneous transform in global frame
        
        float dx_global   = T_rel(0, 2);
        float dy_global   = T_rel(1, 2);
        float dtheta      = std::atan2(T_rel(1, 0), T_rel(0, 0));
        
        Vec3 last_pose = Vec3{
            agent.state.belief[1].position.x,
            agent.state.belief[1].position.y,
            agent.state.belief[1].orientation
        };
        Vec3 measurement{
            last_pose.x + dx_global,
            last_pose.y + dy_global,
            last_pose.z + dtheta
        };

        // We sample noise from the sensor noise model
        // and use it to compute the measurement noise covariance.
        // This approach is opted for over using fixed values.
        // This approach introduces plenty of needed improvements for
        // efficient and accurate noise modelling.
        std::vector<float> noise_samples;
        for (int i = 0; i < n_samples; ++i) 
        {
            float sampled_noise = agent.sensors->GetSensor<RayCastCallback>()->GetNoiseModel()->get_noise();
            noise_samples.push_back(sampled_noise);
        }
        Mat3x3 measurement_noise = Mat3x3::identity() * NoiseVarianceEstimator::GetVariance(noise_samples);

        // Correct state estimate with measurement
        agent.estimator->Correct(
            agent.state.belief[0],
            agent.state.belief[1],
            measurement,
            measurement_noise,
            timestep
        );
    }
}

void Agents::SetBody(AgentEntity& entity) 
{
    if (
        (entity.physics.body != nullptr) && 
        (entity.physics.body->GetWorld() == &world)
    ) {
        entity.physics.body = nullptr;
    }

    // Set variables for easy access
    float width      = entity.config.width;
    float height     = entity.config.height;
    float position_x = entity.state.gt.position.x;
    float position_y = entity.state.gt.position.y;
    float velocity_x = entity.state.gt.velocity.x;
    float velocity_y = entity.state.gt.velocity.y;
    float orientation = entity.state.gt.orientation;
    float angular_z  = entity.state.gt.angular_velocity.z;
    bool is_dynamic  = entity.config.is_dynamic;
    bool does_rotate = entity.config.does_rotate;
    b2Body*& body    = entity.physics.body;

    b2BodyDef bodyDef;
    bodyDef.position.Set(position_x, position_y);
    bodyDef.type = is_dynamic ? b2_dynamicBody : b2_staticBody;
    bodyDef.fixedRotation = does_rotate;
    bodyDef.linearDamping = 0.0f;
    bodyDef.angularDamping = 0.0f;
    bodyDef.bullet = true;
    bodyDef.awake = true;
    body = world.CreateBody(&bodyDef);

    // Set agent state
    body->SetTransform(b2Vec2(position_x, position_y), orientation);
    body->SetLinearVelocity(b2Vec2(velocity_x, velocity_y));
    body->SetAngularVelocity(angular_z);

    // Create a square shape for the body
    b2PolygonShape boxShape;
    boxShape.SetAsBox(width / 2.0f, height / 2.0f);

    // Set fixture for the body
    b2FixtureDef fixtureDef;
    fixtureDef.shape = &boxShape;
    fixtureDef.density = 1.0f;
    fixtureDef.friction = 0.7f;
    fixtureDef.restitution = 0.5f;  // 1.0 is perfectly elastic
    fixtureDef.isSensor = false;
    b2Fixture* fixture = body->CreateFixture(&fixtureDef);

    // Set mass data for the body
    b2MassData massData;
    massData.mass = fixtureDef.density * width * height;
    massData.center = b2Vec2(0.0f, 0.0f);
    massData.I = (1.0f / 12.0f) * massData.mass * (width * width + height * height);
    body->SetMassData(&massData);

    // Assign body to collision metadata
    auto* metadata_ptr = entity.metadata.get();
    body->GetUserData().pointer = reinterpret_cast<uintptr_t>(metadata_ptr);
}

std::unique_ptr<VehicleKinematics> 
Agents::SetKinematicsModel(
    VehicleType type,
    const DynamicsCoefficients& coefficients,
    float min_vel,
    float max_vel
) {
    switch (type) 
    {
        case VehicleType::OMNI: 
        {
            auto omni_physics = std::make_unique<OmniPhysics>(coefficients);
            auto kinematics = std::make_unique<OmniKinematics>(std::move(omni_physics), min_vel, max_vel);
            return std::move(kinematics);
        }
        default: 
        {
            throw std::invalid_argument("Unknown kinematics type");
        }
    }
}

void Agents::SetUsingStateEstimation(bool is_estimate)
{
    for (auto& [id, agent] : this->owned_agents)
    {
        agent.SetUsingStateEstimation(is_estimate);
    }
}