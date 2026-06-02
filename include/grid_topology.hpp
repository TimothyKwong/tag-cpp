#pragma once

#include <box2d/box2d.h>

#include <vector>
#include <queue>

template <typename GridType>
class GridTopology
{
    public:
    static bool IsConnected(const GridType& grid);

    private:
    static int CountConnectedComponents(const GridType& grid);
    static void FloodFill(const GridType& grid, int i, int j, std::vector<std::vector<bool>>& visited);
};

#include "grid_topology.tpp"