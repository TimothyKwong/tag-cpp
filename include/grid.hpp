#pragma once

#include "math_types.hpp"
#include "grid_types.hpp"

#include <vector>
#include <algorithm>

#include <iostream>

struct Grid
{
public:
    int cols; // x axis
    int rows; // y axis
    float cell_size;
    float origin_x;
    float origin_y;
    std::vector<CellState> occupancy;

    Grid() = default;
    Grid(int cols, int rows, float cell_size, float origin_x, float origin_y, CellType s0, bool is_centered = false);
    virtual ~Grid() = default;

    void MarkOccupanciedPoint(float x, float y, CellType type);
    void MarkOccupanciedPoint(float x, float y, CellState state);
    void MarkOccupanciedArea(float x, float y, float width, float height, CellState state);

    const std::vector<Vec2> GetUnoccupiedCells() const;

    void CenterOnAgent(float agent_x, float agent_y);

    Vec2 GridToWorld(int i, int j) const;
    float GridToWorldX(int i) const;
    float GridToWorldY(int h) const;

    int WorldToGridX(float world_x) const;
    int WorldToGridY(float world_y) const;

    bool IsAreaFree(int i, int j, int w, int h) const;
    bool IsFree(int i, int j) const;
    bool IsInside(int i, int j) const;
    bool IsOccupied(int i, int j) const;
    bool IsOccupied(float i, float j) const;

    CellType GetCellState(int i, int j) const;
    CellType GetCellState(float x, float y) const;

    void Reset();
    void ViewGrid() const;

private:
    int IndexAt(float x, float y) const;
};