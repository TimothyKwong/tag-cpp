#pragma once

#include "agent_types.hpp"
#include "agent_entity.hpp"
#include "sanity_checks.hpp"

#include <math.h>
#include <vector>
#include <memory>
#include <unordered_map>

struct RewardEquation
{
    /**
     * The reward functions can be used to shape the learning signal for
     * strategic tradeoffs, intra-predator tension, coopetition, etc.
     */

    /**
     * @brief Computes a normalized, non-linear reward based on a power-law equation.
     *
     * This reward function provides a shaped signal that increases with the input `x`,
     * which typically represents some environmental quantity (e.g., overlap, proximity, etc.).
     * It ensures a reward of:
     *   - **1.0** when `x` is zero (no interaction),
     *   - **100.0** when `x` is maximum (full interaction),
     * using smooth, continuous scaling in between.
     *
     * The formula used is:
     *
     *     reward = (base^(1 - p) * x^p) * 0.99 + c
     *     y = (b ^ (1 - p) * x ^ p) * 0.99 + c; b = 100; p = 1; c = 0
     *
     * Where:
     *   - `x`    : A scalar in the range [0, base], representing e.g., percent overlap.
     *   - `base` : Scaling constant
     *   - `p`    : A shaping exponent
     *   - `c`    : A constant offset
     *
     * Behavior:
     * ---------
     * - Ensures `reward = 1` when x = 0, and `reward = 100` when x = base.
     * - Produces **concave growth** (for p > 1), rewarding high values more heavily.
     * - Prevents flat gradients at low `x` by avoiding zero reward.
     * - Suitable for RL environments where **partial credit** or **proximity reward**
     *   is needed to prevent agents from stalling.
     *
     * Use Cases:
     * ----------
     * - Approximating sparse terminal signals (like contact or capture) with
     *   dense intermediate feedback.
     * - Penalizing or rewarding agents based on degree of contact, overlap, or
     *   other continuous-valued metrics.
     *
     * Example:
     * --------
     *   compute_default(0.0f)   → 1.0   (collision, no intersection)
     *   compute_default(100.0f) → 100.0 (collision, max interaction)
     *   compute_default(50.0f)  → moderate shaped reward (based on p)
     *
     */
    static float compute_default(float x, float base = 100.0f, float p = 2.0f, float c = 0.0f) {
        return (std::pow(base, 1.0f - p) * std::pow(x, p)) * 0.99f + c;
    }

    static float compute_exchange(float amt, float taker, float giver) {
        return std::min(amt, std::max(giver, 0.0f));
    }
};

struct RewardConfig
{
    struct PerType
    {
        float reward_if_terminal = 0.0f;
        float reward_if_not_terminal = 0.0f;
    }   good, bad;

    const PerType& get(const AgentType& type) const 
    {
        switch (type) {
            case AgentType::GOOD: return good;
            case AgentType::BAD:  return bad;
            default: throw std::runtime_error("Unhandled AgentType in RewardConfig::get");
        }
    }
};

class RewardSystem
{
public:
    virtual ~RewardSystem() = default;
    virtual std::unordered_map<int, float> compute_reward(
        const std::unordered_map<int, AgentEntity>& agents
    ) = 0;
};

class DefaultRewardSystem : public RewardSystem 
{
public:
    DefaultRewardSystem(const RewardConfig& reward_cfg);

    std::unordered_map<int, float> compute_reward(
        const std::unordered_map<int, AgentEntity>& agents
    ) override;

private:
    RewardConfig reward_cfg;
    RewardEquation equation;

    std::unordered_map<int, float> compute_terminal_reward(
        const AgentEntity& egoagent,
        const std::unordered_map<int, AgentEntity>& agents
    );
};
