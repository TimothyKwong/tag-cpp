#include "obstacle.hpp"

b2AABB ObstacleInfo::ComputePredictedAABB() const 
{
    b2AABB aabb;
    aabb.lowerBound = {FLT_MAX, FLT_MAX};
    aabb.upperBound = {-FLT_MAX, -FLT_MAX};

    // Apply rotation and translation
    for (auto& point : GetApproximateLocalBounds()) 
    {
        float cos_theta = std::cos(orientation_radians);
        float sin_theta = std::sin(orientation_radians);

        float x = point.x * cos_theta - point.y * sin_theta + position_x;
        float y = point.x * sin_theta + point.y * cos_theta + position_y;

        aabb.lowerBound.x = std::min(aabb.lowerBound.x, x);
        aabb.lowerBound.y = std::min(aabb.lowerBound.y, y);
        aabb.upperBound.x = std::max(aabb.upperBound.x, x);
        aabb.upperBound.y = std::max(aabb.upperBound.y, y);
    }

    return aabb;
}

b2AABB ObstacleInfo::ComputeAABB() const
{
    b2AABB combinedAABB;
    combinedAABB.lowerBound = {FLT_MAX, FLT_MAX};
    combinedAABB.upperBound = {-FLT_MAX, -FLT_MAX};

    if (!body) return combinedAABB;

    for (b2Fixture* f = body->GetFixtureList(); f != nullptr; f = f->GetNext())
    {
        b2AABB fixtureAABB;
        f->GetShape()->ComputeAABB(&fixtureAABB, body->GetTransform(), 0);
        combinedAABB.Combine(fixtureAABB);
    }
    return combinedAABB;
}

void ObstacleInfo::SetBody(
    b2World* world
) {
    // Box2D body definition
    b2BodyDef bodyDef;
    bodyDef.position.Set(position_x, position_y);
    bodyDef.angle = orientation_radians; 
    bodyDef.type = is_dynamic ? b2_dynamicBody : b2_staticBody;
    bodyDef.fixedRotation = true;
    bodyDef.linearDamping = 0.0f;
    bodyDef.angularDamping = 0.0f;
    bodyDef.bullet = is_bullet;
    bodyDef.awake = is_awake;

    body = world->CreateBody(&bodyDef);
    body->SetAwake(is_awake);

    switch(shape) 
    {
        case ObstacleShape::SQUARE: {
            b2PolygonShape box;
            box.SetAsBox(width / 2.0f, height / 2.0f);

            b2Fixture* fixture = body->CreateFixture(&box, 1.0f);
            fixture->GetUserData().pointer = static_cast<uintptr_t>(ObstacleShape::SQUARE);
            
            break;
        }

        /* Add shape creation here */
        
        default: {
            break;
        }
    }

    // Set mass data for the body
    b2MassData massData;
    massData.mass = 999;
    massData.center = b2Vec2(0.0f, 0.0f);
    massData.I = (1.0f / 12.0f) * massData.mass * (width * width + height * height);
    body->SetMassData(&massData);
}

std::vector<b2Vec2> ObstacleInfo::GetApproximateLocalBounds() const 
{
    switch (shape) 
    {
        case ObstacleShape::SQUARE: 
        {
            float hw = width  * 0.5f;
            float hh = height * 0.5f;
            return {{-hw,-hh}, {+hw,-hh}, {+hw,+hh}, {-hw,+hh}};
        }

        default:
            return {};
    }
}