#include "occupancy.hpp"

OnlineLocalOccupancyMap::OnlineLocalOccupancyMap(
    int cols, 
    int rows, 
    float cell_size, 
    float origin_x, 
    float origin_y
) : grid(cols, rows, cell_size, origin_x, origin_y, CellType::Unknown, true)
{}

void OnlineLocalOccupancyMap::UpdateUsingRays(
    const std::vector<HitInfo>& hits, 
    const Vec3& pose
) {
    grid.Reset();

    grid.CenterOnAgent(pose.x, pose.y);
    
    for (const auto& hit : hits) 
    {
        grid.MarkOccupanciedPoint(hit.point.x, hit.point.y, hit.state);
    }

    grid.MarkOccupanciedPoint(pose.x, pose.y, CellType::Dynamic); // Optional
}

const Grid& OnlineLocalOccupancyMap::GetGrid() const 
{
    return grid;
}

Vec2 WorldToLocalTransformation(
    const Vec2& world_point,
    const Vec3& robot_pose
) {
    // Translate so robot is origin
    float dx = world_point.x - robot_pose.x;
    float dy = world_point.y - robot_pose.y;

    // Rotate into robot's frame (heading = 0 means facing +X)
    float cos_a = std::cos(-robot_pose.z);
    float sin_a = std::sin(-robot_pose.z);

    return Vec2(
        dx * cos_a - dy * sin_a,
        dx * sin_a + dy * cos_a
    );
}