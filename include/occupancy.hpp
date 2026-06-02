#pragma once

#include "agent_types.hpp"
#include "raycast.hpp"
#include "grid.hpp"

#include <vector>
#include <array>
#include <unordered_set>
#include <cstdint>
#include <cassert>

class OnlineLocalOccupancyMap 
{
public:
    OnlineLocalOccupancyMap(int cols, int rows, float cell_size, float origin_x, float origin_y);
    virtual ~OnlineLocalOccupancyMap() = default;

    void UpdateUsingRays(const std::vector<HitInfo>& hits, const Vec3& pose);
    const Grid& GetGrid() const;

private:
    Grid grid;
};
