#pragma once

#include "grid_types.hpp"
#include <box2d/box2d.h>
#include <vector>

struct RayCastCollector : public b2RayCastCallback 
{
public:
    struct Hit 
    {
        b2Vec2 point;
        b2Vec2 normal;
        float fraction;
        b2Fixture* fixture;

        Hit(const b2Vec2& p, const b2Vec2& n, float f, b2Fixture* fi)
            : point(p), normal(n), fraction(f), fixture(fi) {}
    };

    b2Body* ignore_body = nullptr;

    float ReportFixture(
        b2Fixture* fixture, 
        const b2Vec2& point,
        const b2Vec2& normal, 
        float fraction
    ) override {
        // return -1 to filter
        // return 0 to terminate raycast
        // return 1 to continue raycast without clipping
        // return fraction to clip the ray for closest hit

        // Ignore sensors and the body to be ignored
        if (fixture->IsSensor() || fixture->GetBody() == ignore_body) 
        {
            return -1.0f;
        }
        
        // For dynamic bodies, we want to record the hit point as the center of the body
        // This is because the hit point may be on the edge of the body, which can
        // lead to incorrect distance calculations and noisy measurements.
        // We approximate the center by using the body's position.
        // Note: This assumes the body is convex and not too large.
        if (fixture->GetBody()->GetType() == b2_dynamicBody) 
        {
            b2Vec2 position = fixture->GetBody()->GetPosition();
            float dx = position.x - point.x;
            float dy = position.y - point.y;
            float body_fraction = std::sqrt(dx*dx + dy*dy) / fraction;
            candidates.emplace_back(position, normal, body_fraction, fixture);
        } 
        else 
        {
            candidates.emplace_back(point, normal, fraction, fixture);
        }
        
        return fraction;
    }

    std::vector<Hit> GetClosestHits(size_t N = 1)
    {
        if (N == 0) return {};

        std::vector<Hit> closestHits;
        closestHits.reserve(N);

        for (const auto& hit : candidates) 
        {
            if (closestHits.size() < N) 
            {
                closestHits.push_back(hit);

                // Insertion sort to maintain ascending fraction order
                size_t i = closestHits.size() - 1;
                while (i > 0 && closestHits[i].fraction < closestHits[i-1].fraction) {
                    std::swap(closestHits[i], closestHits[i-1]);
                    --i;
                }
            } 
            else if (hit.fraction < closestHits[N-1].fraction) 
            {
                // Replace the farthest (last) element
                closestHits[N-1] = hit;
                
                // Bubble it up to maintain ascending order
                size_t i = N - 1;
                while (i > 0 && closestHits[i].fraction < closestHits[i-1].fraction) {
                    std::swap(closestHits[i], closestHits[i-1]);
                    --i;
                }
            }
        }

        return closestHits;
    }

private:
    std::vector<Hit> candidates = {};
    float closestFraction = std::numeric_limits<float>::infinity();
    b2Vec2 closestPoint;
    b2Vec2 closestNormal;
    b2Fixture* closestFixture = nullptr;
};