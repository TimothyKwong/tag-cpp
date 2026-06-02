#pragma once

struct NoConstraint 
{
    template <typename AdjList, typename NodeT>
    static bool canAddEdge(const AdjList&, NodeT, NodeT) {
        return true;
    }
};

struct AcyclicConstraint 
{
    template <typename AdjList, typename NodeT>
    static bool canAddEdge(const AdjList& adj, NodeT u, NodeT v) 
    {
        std::unordered_set<NodeT> visited;

        std::function<bool(NodeT)> dfs = [&](NodeT cur) {
            if (cur == u) return true;
            if (!visited.insert(cur).second) return false;
            for (auto neighbor : adj.at(cur))
                if (dfs(neighbor)) return true;
            return false;
        };

        return !dfs(v);
    }
};

struct SingleParentConstraint 
{
    template <typename AdjList, typename NodeT>
    static bool canAddEdge(const AdjList& adj, NodeT parent, NodeT child) 
    {
        int parentCount = 0;
        for (auto& [n, edges] : adj)
            if (edges.count(child)) parentCount += 1;
        return parentCount == 0;
    }
};
