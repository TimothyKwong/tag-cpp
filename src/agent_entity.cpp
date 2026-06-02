#include "agent_entity.hpp"

void AgentEntity::SetAction(
    AgentTwist twist, 
    float timestep
) {
    kinematics->ComputeVelocity(twist);
    this->SetBodyVelocity(twist.vx, twist.vy, timestep);
    this->SetBodyAngularVelocity(twist.omega);

    kinematics->physics->ApplyVehiclePhysics(physics.body, twist, timestep);

    if (estimator) 
    { 
        auto& current_belief = state.belief[0];
        state.belief.push(current_belief);
        estimator->Predict(current_belief, twist, timestep);
    }
}

void AgentEntity::SetStatePosition(float px, float py)
{
    state.gt.position.x = px;
    state.gt.position.y = py;
}

void AgentEntity::SetStateVelocity(float vx, float vy) 
{
    state.gt.velocity.x = vx;
    state.gt.velocity.y = vy;
}

void AgentEntity::SetAngularVelocity(float vx, float vy, float vz)
{
    state.gt.angular_velocity.x = vx;
    state.gt.angular_velocity.y = vy;
    state.gt.angular_velocity.z = vz;
}

void AgentEntity::SetBodyPosition(float x, float y) 
{
    physics.body->SetTransform(b2Vec2(x, y), physics.body->GetAngle());
}

void AgentEntity::SetBodyVelocity(float x, float y)
{
    physics.body->SetLinearVelocity(b2Vec2(x, y));
}

void AgentEntity::SetBodyVelocity(float x, float y, float dt)
{
    // If acceleration is not applied, physics engine defaults to step velocity.
    this->throttler.ApplyAcceleration(physics.body, b2Vec2(x, y), dt);
}

void AgentEntity::SetBodyAngularVelocity(float w)
{
    physics.body->SetAngularVelocity(w);
}

void AgentEntity::SetStateReward(float r)
{
    state.reward += r;
}

void AgentEntity::UpdateOccupancyMap() 
{
    if (!occupancy) { throw std::runtime_error("Occupancy map undefined.\n"); }
    if (!sensors) { throw std::runtime_error("Sensor undefined.\n"); }

    Vec3 pose;

    if (IsUsingStateEstimation())
    {
        pose = Vec3{
            state.belief.front()->position.x, 
            state.belief.front()->position.y, 
            state.belief.front()->orientation
        };
    }
    else
    {
        pose = Vec3{
            physics.body->GetPosition().x, 
            physics.body->GetPosition().y,
            physics.body->GetAngle()
        };
    }

    auto hits = sensors->GetSensor<RayCastCallback>()->GetHits();
    occupancy->UpdateUsingRays(hits, pose);
}

bool AgentEntity::IsUsingStateEstimation() const
{
    return is_estimate;
}

void AgentEntity::SetUsingStateEstimation(bool is_estimate)
{
    this->is_estimate = is_estimate;
}

AgentTransition AgentEntity::GetParameters(bool get_estimated) const
{
    b2Vec2 pos;
    b2Vec2 vel;
    float angle;
    float ang_vel;

    if (!get_estimated) {
        pos = physics.body->GetPosition();
        vel = physics.body->GetLinearVelocity();
        angle = physics.body->GetAngle();
        ang_vel = physics.body->GetAngularVelocity();
    } else {
        pos = state.belief[0].position;
        vel = state.belief[0].velocity;
        angle = state.belief[0].orientation;
        ang_vel = state.belief[0].angular_velocity.z;  // Assuming z is yaw rate
    }

    AgentTransition transition;
    transition.id = config.id;
    transition.px = pos.x;
    transition.py = pos.y;
    transition.omega = angle;
    transition.vx = vel.x;
    transition.vy = vel.y;
    transition.wz = ang_vel;
    transition.type = static_cast<float>(config.type);  // careful: enum cast
    transition.reward = state.reward;
    transition.is_terminal = state.is_terminal;

    return transition;
}