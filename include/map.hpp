/**
 * @file map.hpp
 * @brief Defines classes and data structures for 
 * creating and maintaining a world occupancy map.
*/

#pragma once

#include "obstacle.hpp"
#include "grid.hpp"
#include "grid_topology.hpp"
#include "random_engine.hpp"

#include <box2d/box2d.h>

#include <random>
#include <vector>
#include <memory>
#include <cstdint>

struct MapConfig
{
    float origin_x;
    float origin_y;
    float world_width; 
    float world_height;
    float agent_max_x;
    float agent_max_y;
    int min_obstacles;
    int max_obstacles;
    float cell_size;
    float safety_margin;
    RandomEngine rng;

    MapConfig(
        float origin_x,
        float origin_y,
        float world_width, 
        float world_height,
        float agent_max_x,
        float agent_max_y,
        int min_obstacles,
        int max_obstacles,
        float cell_size,
        float safety_margin,
        RandomEngine rng
    ) : origin_x(origin_x),
        origin_y(origin_y),
        world_width(world_width),
        world_height(world_height),
        agent_max_x(agent_max_x),
        agent_max_y(agent_max_y),
        min_obstacles(min_obstacles),
        max_obstacles(max_obstacles),
        cell_size(cell_size),
        safety_margin(safety_margin),
        rng(rng)
    {}
};

class Map
{
public:
    Map(b2World& world, MapConfig config);
    virtual ~Map();
    
    void AttachMapToWorld();
    void ResetMap();

    const Grid& GetMap();
    std::vector<const ObstacleInfo*> GetObstacles();
    const std::vector<Vec2>& FindLegalSpawn(float agent_width, float agent_height);
    
private:
    float boundary_thickness = 3.0f;
    
    b2World& world;
    MapConfig config;
    Grid master_grid;

    std::vector<b2Body*> owned_bodies = {};
    std::vector<std::unique_ptr<ObstacleInfo>> owned_obstacles = {};
    std::vector<Vec2> candidate_spawns = {};

    void SetBoundary(b2World& world);

    ObstacleInfo CreateObstacle(
        ObstacleShape shape,
        uint32_t id,
        bool is_dynamic,
        float width,
        float height,
        float position_x,
        float position_y,
        float orientation_radians,
        bool is_bullet,
        bool is_awake
    );

    Vec2 FindMaxFreeSizeAround(
        const Grid& grid,
        int x, 
        int y,
        int cols,
        int rows
    );

    bool CanFitCorridor(
        const Grid& grid, 
        float corridor_width, 
        float corridor_height,
        int i, 
        int j
    );

    bool SampleAndPlaceObstacleAdaptive(
        ObstacleInfo& obstacle,
        const ObstacleShape& shape,
        Grid& occupancy_grid,
        float world_width, 
        float world_height,
        float min_w, 
        float max_w,
        float min_h, 
        float max_h
    );

    void GenerateValidObstacleSet(
        b2World& world,
        std::vector<std::unique_ptr<ObstacleInfo>>& out_obstacles,
        Grid& out_grid,
        int min_obs,
        int max_obs,
        float origin_x,
        float origin_y,
        float world_width,
        float world_height,
        float agent_width,
        float agent_height,
        float safety_margin
    );
};