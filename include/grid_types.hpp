#pragma once

#include <cstdint>
#include <algorithm>

enum class CellType : int8_t
{
    Unknown = -1,
    Free,
    Static,
    Dynamic
};

struct CellState
{
    CellType type = CellType::Unknown;
    std::uintptr_t collision_ptr = 0;

    CellState() = default;
    CellState(CellType t): type(t) {}
    CellState(CellType t, std::uintptr_t ptr): type(t), collision_ptr(ptr) {}
};