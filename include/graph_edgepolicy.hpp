#pragma once

#include <unordered_map>
#include <unordered_set>
#include <vector>

struct SingleEdge 
{
    template <typename NodeT>
    using Container = std::unordered_set<NodeT>;

    template <typename ContainerT, typename NodeT>
    static void add(ContainerT& c, NodeT v) { c.insert(v); }

    template <typename ContainerT, typename NodeT>
    static void remove(ContainerT& c, NodeT v) { c.erase(v); }

    template <typename ContainerT>
    static std::vector<typename ContainerT::value_type>
    neighbors(const ContainerT& c) { return {c.begin(), c.end()}; }
};

struct MultiEdge 
{
    template <typename NodeT>
    using Container = std::unordered_map<NodeT, int>;

    template <typename ContainerT, typename NodeT>
    static void add(ContainerT& c, NodeT v) { c[v]++; }

    template <typename ContainerT, typename NodeT>
    static void remove(ContainerT& c, NodeT v) {
        if (--c[v] <= 0) c.erase(v);
    }

    template <typename ContainerT>
    static std::vector<typename ContainerT::key_type>
    neighbors(const ContainerT& c) {
        std::vector<typename ContainerT::key_type> result;
        for (auto& [n, count] : c)
            for (int i = 0; i < count; i++) result.push_back(n);
        return result;
    }
};
