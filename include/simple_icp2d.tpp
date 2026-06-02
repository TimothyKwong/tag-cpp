#include "simple_icp2d.hpp"

template <typename T>
ICP2D::Cloud ICP2D::hits_to_points(
    const std::vector<T>& hits
) const {
    ICP2D::Cloud cloud;
    cloud.reserve(hits.size());

    for (const auto& hit : hits)
    {
        if (!hit.hit_detected) { continue; }
        cloud.emplace_back(hit.point.x, hit.point.y);
    }

    return cloud;
}