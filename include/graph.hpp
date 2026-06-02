#pragma once

#include "graph_node.hpp"
#include "graph_edgepolicy.hpp"
#include "graph_directionpolicy.hpp"
#include "graph_constraintpolicy.hpp"

template <typename T, typename EdgePolicy, typename DirectionPolicy, typename ConstraintPolicy>
class Graph 
{
public:
    using NodeType = Node<T>;
    using AdjList  = std::unordered_map<NodeType*, typename EdgePolicy::template Container<NodeType*>>;

private:
    AdjList adj;

public:
    NodeType* addNode(const T& value) {
        NodeType* n = new NodeType(value);
        adj[n];
        return n;
    }

    void removeNode(NodeType* node) {
        adj.erase(node);
        for (auto& [other, edges] : adj)
            EdgePolicy::remove(edges, node);
        delete node;
    }

    void addEdge(NodeType* u, NodeType* v) {
        if (ConstraintPolicy::canAddEdge(adj, u, v)) {
            DirectionPolicy::template addEdge<EdgePolicy>(adj, u, v);
        } else {
            throw std::runtime_error("Constraint violation: cannot add edge");
        }
    }

    void removeEdge(NodeType* u, NodeType* v) {
        DirectionPolicy::removeEdge(adj, u, v);
    }

    std::vector<NodeType*> neighbors(NodeType* u) const {
        return EdgePolicy::neighbors(adj.at(u));
    }
};