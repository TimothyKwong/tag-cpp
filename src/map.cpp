#include "map.hpp"

Map::Map(
    b2World& world, 
    MapConfig config
): 
    world(world),
    config(config)
{
    assert(config.cell_size > 0.0f);
    assert(
        (config.min_obstacles >= 0) && 
        (config.max_obstacles >= 0) && 
        (config.max_obstacles >= config.min_obstacles)
    );
    
    const int cols = static_cast<int>(std::ceil(config.world_width / config.cell_size));
    const int rows = static_cast<int>(std::ceil(config.world_height / config.cell_size));

    // Initialize master grid
    master_grid = Grid(cols, rows, config.cell_size, config.origin_x, config.origin_y, CellType::Free);

    GenerateValidObstacleSet(
        world,
        owned_obstacles,
        master_grid,
        config.min_obstacles,
        config.max_obstacles,
        config.origin_x,
        config.origin_y,
        config.world_width,
        config.world_height,
        config.agent_max_x,
        config.agent_max_y,
        config.safety_margin
    );
}

Map::~Map()
{
    owned_bodies.clear();
    owned_obstacles.clear();
}

void Map::AttachMapToWorld()
{
    this->SetBoundary(world);

    for (auto& obstacle : this->owned_obstacles) 
    {
        obstacle->SetBody(&world);
    }
}

std::vector<const ObstacleInfo*> Map::GetObstacles()
{
    std::vector<const ObstacleInfo*> result;

    for (const auto& ptr : this->owned_obstacles) 
    {
        result.push_back(ptr.get());
    }

    return result;
}

const Grid& Map::GetMap()
{
    return this->master_grid;
}

void Map::SetBoundary(b2World& world) 
{
    const float W  = this->config.world_width;
    const float H  = this->config.world_height;
    const float ox = this->config.origin_x;
    const float oy = this->config.origin_y;
    const float t  = this->boundary_thickness;
    const float cs = master_grid.cell_size;
    const float eps = 1e-6f;

    struct Rect { float cx, cy, hx, hy; };
    Rect rects[4];

    // --- Bottom wall ---
    {
        float inside_y = oy + cs;
        float outside_y = inside_y - (t - cs);
        rects[0].cy = (inside_y + outside_y) / 2;
        rects[0].cx = ox + W / 2;
        rects[0].hx = W / 2;
        rects[0].hy = (inside_y - outside_y) / 2;
    }

    // --- Top wall ---
    {
        float inside_y = oy + H - cs;
        float outside_y = inside_y + (t - cs);
        rects[1].cy = (inside_y + outside_y) / 2;
        rects[1].cx = ox + W / 2;
        rects[1].hx = W / 2;
        rects[1].hy = (outside_y - inside_y) / 2;
    }

    // --- Left wall ---
    {
        float inside_x = ox + cs;
        float outside_x = inside_x - (t - cs);
        rects[2].cx = (inside_x + outside_x) / 2;
        rects[2].cy = oy + H / 2;
        rects[2].hx = (inside_x - outside_x) / 2;
        rects[2].hy = H / 2;
    }

    // --- Right wall ---
    {
        float inside_x = ox + W - cs;
        float outside_x = inside_x + (t - cs);
        rects[3].cx = (inside_x + outside_x) / 2;
        rects[3].cy = oy + H / 2;
        rects[3].hx = (outside_x - inside_x) / 2;
        rects[3].hy = H / 2;
    }

    for (int i = 0; i < 4; ++i)
    {
        // Set boundary body in Box2D world
        b2BodyDef def;
        def.type = b2_staticBody;
        def.position.Set(rects[i].cx, rects[i].cy);

        b2Body* body = world.CreateBody(&def);
        this->owned_bodies.push_back(body);

        b2PolygonShape box; 
        box.SetAsBox(rects[i].hx, rects[i].hy);

        b2FixtureDef fixtureDef;
        fixtureDef.shape = &box;
        fixtureDef.density = 0.0f;
        fixtureDef.friction = 0.3f;
        fixtureDef.restitution = 0.0f;
        
        b2Fixture* fixture = body->CreateFixture(&fixtureDef);
        fixture->GetUserData().pointer = static_cast<uintptr_t>(ObstacleShape::BOUNDARY);

        // Mark exactly 1 cell inside
        int i0, j0, i1, j1;
        if (i == 0) { // bottom
            i0 = 0; i1 = master_grid.cols - 1;
            j0 = 0; j1 = 0;
        }
        else if (i == 1) { // top
            i0 = 0; i1 = master_grid.cols - 1;
            j0 = master_grid.rows - 1; j1 = master_grid.rows - 1;
        }
        else if (i == 2) { // left
            i0 = 0; i1 = 0;
            j0 = 0; j1 = master_grid.rows - 1;
        }
        else { // right
            i0 = master_grid.cols - 1; i1 = master_grid.cols - 1;
            j0 = 0; j1 = master_grid.rows - 1;
        }

        for (int j = j0; j <= j1; ++j) 
        {
            for (int ii = i0; ii <= i1; ++ii) 
            {
                master_grid.occupancy[j * master_grid.cols + ii] = CellType::Static;
            }
        }
    }
}

ObstacleInfo Map::CreateObstacle(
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
) {
    return ObstacleInfo(
        shape,
        id,
        is_dynamic,
        width,
        height,
        position_x,
        position_y,
        orientation_radians,
        is_bullet,
        is_awake
    );
}

bool Map::SampleAndPlaceObstacleAdaptive(
    ObstacleInfo& obstacle,
    const ObstacleShape& shape,
    Grid& current_grid,
    float world_width, 
    float world_height,
    float min_w, 
    float max_w,
    float min_h, 
    float max_h
) {
    auto free_cells = current_grid.GetUnoccupiedCells();
    if (free_cells.empty()) return false;

    auto sample_id = config.rng.randint(100000, 999999);
    auto sample_idx = config.rng.randint(0, free_cells.size() - 1);

    int min_cols = static_cast<int>(std::ceil(min_w / current_grid.cell_size));
    int min_rows = static_cast<int>(std::ceil(min_h / current_grid.cell_size));
    int max_cols = static_cast<int>(std::floor(max_w / current_grid.cell_size));
    int max_rows = static_cast<int>(std::floor(max_h / current_grid.cell_size));

    Grid tester = current_grid;
    int max_tries = 50;

    // Random room placement variant
    for (int attempts = 0; attempts < max_tries; ++attempts) 
    {
        Vec2i cell = free_cells[sample_idx()];
        if (current_grid.IsOccupied(cell.x, cell.y)) continue;

        Vec2 max_cellsize = FindMaxFreeSizeAround(current_grid, cell.x, cell.y, max_cols, max_rows);
        if ((max_cellsize.x < min_cols) || (max_cellsize.y < min_rows)) { continue; }

        // Generate candidate obstacle in world
        Vec2 coord = current_grid.GridToWorld(cell.x, cell.y);

        float max_ow = max_cellsize.x * current_grid.cell_size;
        float max_oh = max_cellsize.y * current_grid.cell_size;
        float ow = config.rng.randfloat(min_w, max_ow)();
        float oh = config.rng.randfloat(min_h, max_oh)();

        int id = sample_id();
        ObstacleInfo candidate = CreateObstacle(
            shape, id, false, ow, oh, coord.x, coord.y, 0.0, false, false
        );

        // Compute obstacle size in world coordinates
        b2AABB aabb = candidate.ComputePredictedAABB();
        float x = aabb.lowerBound.x;
        float y = aabb.lowerBound.y;
        float w = aabb.upperBound.x - aabb.lowerBound.x;
        float h = aabb.upperBound.y - aabb.lowerBound.y;

        tester.MarkOccupanciedArea(x, y, w, h, CellType::Static);

        if (GridTopology<Grid>::IsConnected(tester)) 
        {
            current_grid = tester;
            obstacle     = candidate;
            return true;
        }
    }

    return false;
}

// Scans outward from (x, y) in the grid to find how big an AABB can fit
Vec2 Map::FindMaxFreeSizeAround(
    const Grid& grid,
    int x, 
    int y,
    int cols,
    int rows
) {
    int free_cols = 0;
    int free_rows = 0;

    // Expand to right
    for (int dx = 0; dx < cols; ++dx) 
    {
        if (grid.IsOccupied(x + dx, y)) { break; }
        free_cols += 1;
    }

    // Expand upward from each valid column
    for (int dy = 0; dy < rows; ++dy) 
    {
        bool row_free = true;
        for (int dx = 0; dx < free_cols; ++dx) 
        {
            if (grid.IsOccupied(x + dx, y + dy )) 
            {
                row_free = false;
                break;
            }
        }

        if (!row_free) { break; }
        free_rows += 1;
    }

    return Vec2{
        static_cast<float>(free_cols), 
        static_cast<float>(free_rows)
    };
}

bool Map::CanFitCorridor(
    const Grid& grid, 
    float corridor_width, 
    float corridor_height,
    int i, 
    int j
) {
    int half_w = static_cast<int>((corridor_width / grid.cell_size) / 2);
    int half_h = static_cast<int>((corridor_height / grid.cell_size) / 2);

    for (int dx = -half_w; dx <= half_w; ++dx) 
    {
        for (int dy = -half_h; dy <= half_h; ++dy) 
        {
            int ni = i + dx;
            int nj = j + dy;
            if (!grid.IsInside(ni, nj)) return false;
            if (grid.IsOccupied(ni, nj)) return false;
        }
    }

    return true;
}

void Map::GenerateValidObstacleSet(
    b2World& world,
    std::vector<std::unique_ptr<ObstacleInfo>>& out_obstacles,
    Grid& out_grid,
    int min_obs,
    int max_obs,
    float origin_x,
    float origin_y,
    float world_width,
    float world_height,
    float agent_max_x,
    float agent_max_y,
    float safety_margin
) {
    auto sample_target = config.rng.randint(min_obs, max_obs)();
    auto sample_shape = config.rng.randint(0, static_cast<int>(ObstacleShape::COUNT)-1);

    const float min_w = agent_max_x + safety_margin;
    const float min_h = agent_max_y + safety_margin;
    const float max_w = 5.0f;
    const float max_h = 5.0f;

    for (int i = 0; i < sample_target; ++i)
    {
        ObstacleInfo obstacle;
        ObstacleShape shape = static_cast<ObstacleShape>(sample_shape());

        bool success = SampleAndPlaceObstacleAdaptive(
            obstacle,
            shape,
            out_grid,       // mutable
            world_width,
            world_height,
            min_w, max_w,
            min_h, max_h
        );
        
        if (success) {
            out_obstacles.push_back(std::make_unique<ObstacleInfo>(obstacle));
        }
    }
}

const std::vector<Vec2>& Map::FindLegalSpawn(
    float agent_width, 
    float agent_height
) {
    candidate_spawns.clear();
    const auto& grid = this->master_grid;

    int agent_w_cells = static_cast<int>(std::ceil(agent_width / grid.cell_size));
    int agent_h_cells = static_cast<int>(std::ceil(agent_height / grid.cell_size));

    for (int j = agent_h_cells; j <= grid.rows - agent_h_cells; ++j) 
    {
        for (int i = agent_w_cells; i <= grid.cols - agent_w_cells; ++i) 
        {
            if (grid.IsAreaFree(i, j, agent_w_cells, agent_h_cells)) 
            {
                candidate_spawns.push_back(grid.GridToWorld(i, j));
            }
        }
    }

    return candidate_spawns;
}

void Map::ResetMap()
{
    // TODO: Implement map reset
}