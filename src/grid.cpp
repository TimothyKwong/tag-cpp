#include "grid.hpp"

Grid::Grid(
    int cols, 
    int rows, 
    float cell_size,
    float origin_x,
    float origin_y,
    CellType s0,
    bool is_centered
) : cols(cols), 
    rows(rows), 
    cell_size(cell_size), 
    origin_x(origin_x),
    origin_y(origin_y),
    occupancy(std::vector<CellState>(cols * rows, s0))
{
    if (is_centered)
    {
        this->CenterOnAgent(origin_x, origin_y);
    }
}

int Grid::IndexAt(
    float x, 
    float y
) const {
    int i = WorldToGridX(x);
    int j = WorldToGridY(y);

    if (i < 0 || i >= cols || j < 0 || j >= rows) { return -1; }

    return j * cols + i;
}

void Grid::MarkOccupanciedPoint(
    float x,
    float y,
    CellType type
) {
    int idx = IndexAt(x, y);
    if (idx == -1) return;
    occupancy[idx].type = type;
}

void Grid::MarkOccupanciedPoint(
    float x,
    float y,
    CellState state
) {
    int idx = IndexAt(x, y);
    if (idx == -1) return;
    occupancy[idx] = state;
}

void Grid::MarkOccupanciedArea(
    float x, 
    float y, 
    float width, 
    float height, 
    CellState state
) {
    // TODO: Works with origin at (0, 0), but not (-50, -50)
    // Obstacles will be placed out-of-bound

    float half_w = width * 0.5f;
    float half_h = height * 0.5f;

    float min_x = x - half_w;
    float max_x = x + half_w;
    float min_y = y - half_h;
    float max_y = y + half_h;

    int min_i = WorldToGridX(min_x);
    int max_i = WorldToGridX(max_x);
    int min_j = WorldToGridY(min_y);
    int max_j = WorldToGridY(max_y);

    // Clamp to grid bounds
    max_i = std::min(cols - 1, max_i);
    max_j = std::min(rows - 1, max_j);

    for (int i = min_i; i <= max_i; ++i) // x col
    {
        for (int j = min_j; j <= max_j; ++j) // y row
        {
            occupancy[j * cols + i] = state;
        }
    }
}


const std::vector<Vec2> Grid::GetUnoccupiedCells() const
{
    std::vector<Vec2> free_cells = {};
    for (int row = 0; row < rows; ++row) 
    {
        for (int col = 0; col < cols; ++col) 
        {
            if (IsFree(col, row)) 
            {
                Vec2 coord{
                    static_cast<float>(col), 
                    static_cast<float>(row)
                };
                free_cells.push_back(coord);
            }
        }
    }
    return free_cells;
}

void Grid::CenterOnAgent(
    float agent_x, 
    float agent_y
) {
    origin_x = agent_x - (cols * cell_size) / 2.0f;
    origin_y = agent_y - (rows * cell_size) / 2.0f;
    // origin_x = agent_x - (cols * cell_size) / 2.0f + cell_size / 2.0f;
    // origin_y = agent_y - (rows * cell_size) / 2.0f + cell_size / 2.0f;
}

int Grid::WorldToGridX(
    float world_x
)   const 
{
    float fx = (world_x - origin_x) / cell_size;
    int ix = static_cast<int>(std::lround(fx));
    return std::clamp(ix, 0, cols - 1);
}

int Grid::WorldToGridY(
    float world_y
)   const 
{
    float fy = (world_y - origin_y) / cell_size;
    int iy = static_cast<int>(std::lround(fy));
    return std::clamp(iy, 0, rows - 1);
}

float Grid::GridToWorldX(
    int i
)   const 
{ 
    return origin_x + (i + 0.5f) * cell_size;
}
    
float Grid::GridToWorldY(
    int j
)   const 
{ 
    return origin_y + (j + 0.5f) * cell_size; 
}

Vec2 Grid::GridToWorld(
    int i, 
    int j
)   const 
{
    return Vec2{GridToWorldX(i), GridToWorldY(j)};
}

bool Grid::IsAreaFree(
    int start_i, 
    int start_j, 
    int w_cells, 
    int h_cells
)   const 
{
    for (int dj = 0; dj < h_cells; ++dj) 
    {
        for (int di = 0; di < w_cells; ++di) 
        {
            int i = start_i + di;
            int j = start_j + dj;

            // Out of bounds or occupied
            if (i < 0 || i >= cols || j < 0 || j >= rows || !IsFree(i, j)) 
            {
                return false;
            }
        }
    }
    return true;
}

bool Grid::IsFree(
    int i, 
    int j
)   const 
{
    return (
        IsInside(i, j) && 
        occupancy[j * cols + i].type == CellType::Free
    );
}

bool Grid::IsOccupied(
    float i, // col
    float j  // row
)   const 
{
    i = WorldToGridX(i);
    j = WorldToGridY(j);

    return (
        IsInside(i, j) && 
        occupancy[j * cols + i].type == CellType::Static ||
        occupancy[j * cols + i].type == CellType::Dynamic
    );
}

bool Grid::IsOccupied(
    int i, // col
    int j  // row
)   const 
{
    return (
        IsInside(i, j) && 
        occupancy[j * cols + i].type == CellType::Static ||
        occupancy[j * cols + i].type == CellType::Dynamic
    );
}

bool Grid::IsInside(
    int i, // col
    int j  // row
)   const 
{
    return (i >= 0 && i < cols && j >= 0 && j < rows);
}

CellType Grid::GetCellState(
    int i, 
    int j
) const 
{
    if (IsInside(i, j)) {
        return occupancy[j * cols + i].type;
    }

    return CellType::Unknown;
}

CellType Grid::GetCellState(
    float x, 
    float y
) const 
{
    int i = WorldToGridX(x);
    int j = WorldToGridY(y);

    if (IsInside(i, j)) {
        return occupancy[j * cols + i].type;
    }

    return CellType::Unknown;
}

void Grid::Reset()
{
    std::fill(occupancy.begin(), occupancy.end(), CellType::Unknown);
}

void Grid::ViewGrid() const
{
    int cols = this->cols;
    int rows = this->rows;

    for (int j = rows - 1; j >= 0; --j) 
    {
        for (int i = 0; i < cols; ++i) 
        {
            CellType state = occupancy[j * cols + i].type;
            char symbol;

            if (state == CellType::Dynamic) {
                symbol = 'o';
            } 
            else if (state == CellType::Static) {
                symbol = '#';
            } 
            else if (state == CellType::Free) {
                symbol = '.';
            } 
            else if (state == CellType::Unknown) {
                symbol = '?';
            } 
            else {
                throw std::runtime_error("Unknown CellType encountered.");
            }
            
            std::cerr << symbol;
        }
        std::cerr << "  row " << j << std::endl;
    }
}