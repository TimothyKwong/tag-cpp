#pragma once

#include "math_types.hpp"
#include "grid_types.hpp"
#include "obstacle.hpp"
#include "sensor_noise.hpp"
#include "system_sensors.hpp"
#include "raycast_collector.hpp"

#include <box2d/box2d.h>

#include <vector>
#include <memory>
#include <cstdint>
#include <cmath>
#include <algorithm>

#include <iostream>

struct RaycastParams 
{
    int num_rays;
    float spread_radians;
    float max_length;
    float min_length = 0.01f;

    RaycastParams(
        int num_rays_, 
        float spread_radians_, 
        float max_length_, 
        float min_length_ = 0.01f
    ): 
        num_rays(num_rays_), 
        spread_radians(clamp_fn(spread_radians_)), 
        max_length(max_length_), 
        min_length(min_length_) 
    {}

    private:
    float clamp_fn(float value) {
        return std::min<float>(std::max(0.0f, value), 2.0f * M_PI);
    }
};

struct HitInfo 
{
    Vec2 point;
    Vec2 normal;
    float fraction;
    CellState state;
    bool hit_detected;
    
    HitInfo() = default;
    HitInfo(
        Vec2 point,
        Vec2 normal,
        float fraction,
        CellState state,
        bool hit_detected
    ) : point(point),
        normal(normal),
        fraction(fraction),
        state(state),
        hit_detected(hit_detected)
    {}
};

class RayCastCallback: public SensorBase
{
    public:
    RayCastCallback(
        b2World* world,
        float cell_size,
        const RaycastParams& params,
        std::shared_ptr<SensorNoiseModel> noise
    );
    virtual ~RayCastCallback() = default;

    void Scan(
        const b2Vec2& origin,
        float facing_angle,
        b2Body* ignore
    ) override;

    void ProcessRayHits(
        const Vec2& origin,
        const Vec2& direction,
        float max_length,
        const std::vector<RayCastCollector::Hit>& closest_hits
    );

    bool HasLineOfSight(
        const Vec2& origin,
        const Vec2& target
    );

    void MarkLineOfSight(
        const Vec2& origin,
        const std::vector<HitInfo>& endpoints
    );

    const std::vector<HitInfo>& GetHits();

    SensorNoiseModel* GetNoiseModel() const;
    Vec2 ApplyNoise(const Vec2& p, SensorNoiseModel* noise);

    private:
    static constexpr float LoS_oversample = 10.0f;
    std::vector<HitInfo> hits;

    b2World* world;
    float cell_size;
    RaycastParams params;
    std::shared_ptr<SensorNoiseModel> noise;
};
