#include "raycast.hpp"

RayCastCallback::RayCastCallback(
    b2World* world,
    float cell_size,
    const RaycastParams& params,
    std::shared_ptr<SensorNoiseModel> noise
): 
    world(world),
    cell_size(cell_size),
    params(params), 
    noise(noise),
    hits({})
{}

void RayCastCallback::Scan(
    const b2Vec2& origin, /* sensor location */
    float heading,
    b2Body* ignore
) {
    hits.clear();

    int num_rays         = this->params.num_rays;
    float fov            = this->params.spread_radians;
    float max_length     = this->params.max_length;
    float min_length     = this->params.min_length;

    auto wrapPi = [&](float angle) {
        while (angle < -M_PI) angle += 2 * M_PI;
        while (angle > M_PI) angle -= 2 * M_PI;
        return angle;
    };

    float start_angle = wrapPi(heading - 0.5f * fov);
    float end_angle = wrapPi(heading + 0.5f * fov);

    for (int i = 0; i < num_rays; ++i) 
    {
        float angle_increment = (num_rays == 1) ? 0.0f : (end_angle - start_angle) / (num_rays - 1);
        float ray_angle = wrapPi(start_angle + i * angle_increment);
        b2Vec2 direction(std::cos(ray_angle), std::sin(ray_angle));
        b2Vec2 to = origin + max_length * direction;

        // Skip rays that are too short, where the start and end points are too close.
        // This avoids unnecessary raycasts that would not yield meaningful results.
        // This occurs when the agent is very close to an object in the world.
        // To still equate the ray with a value, we set a minimum length.
        // Clamp 'to' so that the ray length is exactly minimum_cast_length
        if ((to - origin).LengthSquared() < std::pow(min_length, 2)) 
        {
            to = origin + min_length * direction;
        }

        RayCastCollector collector;
        collector.ignore_body = ignore;
        world->RayCast(&collector, origin, to);

        auto closest_hits = collector.GetClosestHits();
        ProcessRayHits(Vec2(origin), Vec2(direction), max_length, closest_hits);
    }

    MarkLineOfSight(Vec2(origin), this->hits);
}

// If we have a hit, process it
// If no hits, we still want to record the maximum distance
// as a free cell in the occupancy grid.
void RayCastCallback::ProcessRayHits(
    const Vec2& origin,
    const Vec2& direction,
    float max_length,
    const std::vector<RayCastCollector::Hit>& closest_hits
) {
    if (closest_hits.empty()) 
    {
        Vec2 candidate = origin + direction * max_length;
        if (HasLineOfSight(origin, candidate)) 
        {
            float fraction_to_use = 1.0f;
            Vec2 hit_normal{0.0f, 0.0f};
            CellType state = CellType::Free;
            bool hit_detected = false;

            Vec2 noisy_point = ApplyNoise(candidate, noise.get());
            hits.emplace_back(noisy_point, hit_normal, fraction_to_use, state, hit_detected);
        }
        return;
    }

    for (const auto& hit : closest_hits) 
    {
        if (hit.fixture == nullptr) continue;

        Vec2 hit_position(hit.point);
        float fraction_to_use = hit.fraction;
        Vec2 hit_normal(hit.normal);
        bool hit_detected = true;
        b2Body* body = hit.fixture->GetBody();

        CellState state;
        switch (body->GetType()) 
        {
            case b2_staticBody:  state.type = CellType::Static;  break;
            case b2_dynamicBody: state.type = CellType::Dynamic; break;
            default:             state.type = CellType::Free;    break;
        }
        state.collision_ptr = body->GetUserData().pointer;

        Vec2 noisy_point = ApplyNoise(hit_position, noise.get());
        hits.emplace_back(noisy_point, hit_normal, fraction_to_use, state, hit_detected);
    }
}

bool RayCastCallback::HasLineOfSight(
    const Vec2& origin,
    const Vec2& target
) {
    class LineOfSightCallback : public b2RayCastCallback {
    public:
        bool blocked = false;
        
        float ReportFixture(b2Fixture* fixture, const b2Vec2& point, const b2Vec2& normal, float fraction) override {
            if (fixture->IsSensor()) return -1.0f;
            blocked = true;
            return 0.0f;
        }
    };

    b2Vec2 p1(origin.x, origin.y);
    b2Vec2 p2(target.x, target.y);
    
    LineOfSightCallback callback;
    world->RayCast(&callback, p1, p2);
    
    return !callback.blocked;
}

void RayCastCallback::MarkLineOfSight(
    const Vec2& origin,
    const std::vector<HitInfo>& endpoints
) {
    if (endpoints.empty()) return;

    std::vector<HitInfo> new_hits;

    for (const auto& hit : endpoints) 
    {
        float dx = hit.point.x - origin.x;
        float dy = hit.point.y - origin.y;
        float distance = std::sqrt(dx*dx + dy*dy);

        int n_steps = std::max(1, static_cast<int>(distance / this->cell_size * LoS_oversample));

        for (int i = 1; i < n_steps; ++i) // Skip origin and end points
        {
            float x = origin.x + i * dx / n_steps;
            float y = origin.y + i * dy / n_steps;

            new_hits.emplace_back(
                Vec2{x, y},
                Vec2{0.0f, 0.0f},
                static_cast<float>(i) / n_steps,
                CellType::Free,
                false
            );
        }
    }

    // Fragile code: Merge newly computed free cells (LoS samples) with the existing hit list.
    // New hits are placed in front of the existing ones so that they are processed first.
    // This ordering is important: free-space samples should not overwrite information
    // about static or dynamic bodies that may already exist later in the hit list.
    this->hits.insert(this->hits.begin(), new_hits.begin(), new_hits.end());
}

const std::vector<HitInfo>& RayCastCallback::GetHits() 
{
    return hits;
}

SensorNoiseModel* RayCastCallback::GetNoiseModel() const
{
    return noise.get();
}

Vec2 RayCastCallback::ApplyNoise(
    const Vec2& p, 
    SensorNoiseModel* noise
) {
    if (!noise) { return p; }
    float nd = noise->get_noise();
    return {p.x + nd, p.y + nd};
}