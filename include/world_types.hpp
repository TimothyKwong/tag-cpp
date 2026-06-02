#pragma once

#include "random_engine.hpp"

struct WorldConfig 
{
    float origin_x;
    float origin_y;
    float width;
    float height;
    float min_velocity;
    float max_velocity;

    WorldConfig(
        float ox,
        float oy,
        float width,
        float height,
        float min_velocity,
        float max_velocity
    ) : origin_x(ox),
        origin_y(oy),
        width(width),
        height(height),
        min_velocity(min_velocity),
        max_velocity(max_velocity)
    {}
};