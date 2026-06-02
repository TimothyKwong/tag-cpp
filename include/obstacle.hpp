#pragma once

#include "grid_types.hpp"
#include "obstacle_types.hpp"

#include <box2d/box2d.h>

#include <vector>
#include <utility>


struct ObstacleInfo
{
    ObstacleShape shape;
    int id;
    bool is_dynamic;
    float width;
    float height;
    float position_x;
    float position_y;
    float orientation_radians;
    bool is_bullet;
    bool is_awake;
    b2Body* body;

    ObstacleInfo() = default;
    ObstacleInfo(
        ObstacleShape shape,
        int id,
        bool is_dynamic,
        float width, 
        float height,
        float position_x,
        float position_y,
        float orientation_radians,
        bool is_bullet,
        bool is_awake
    ) : shape(shape),
        id(id),
        is_dynamic(is_dynamic),
        width(width),
        height(height),
        position_x(position_x),
        position_y(position_y),
        orientation_radians(orientation_radians),
        is_bullet(is_bullet),
        is_awake(is_awake),
        body(nullptr)
    {}
    virtual ~ObstacleInfo() = default;

    void SetBody(b2World* world);
    b2AABB ComputePredictedAABB() const;
    b2AABB ComputeAABB() const;

    private:
    std::vector<b2Vec2> GetApproximateLocalBounds() const; 
};