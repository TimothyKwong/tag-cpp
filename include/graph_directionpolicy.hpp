#pragma once

template <typename EdgePolicy>
struct Undirected 
{
    template <typename AdjT, typename NodeT>
    static void addEdge(AdjT& adj, NodeT u, NodeT v) {
        EdgePolicy::add(adj[u], v);
        EdgePolicy::add(adj[v], u);
    }

    template <typename AdjT, typename NodeT>
    static void removeEdge(AdjT& adj, NodeT u, NodeT v) {
        EdgePolicy::remove(adj[u], v);
        EdgePolicy::remove(adj[v], u);
    }
};

template <typename EdgePolicy>
struct Directed 
{
    template <typename AdjT, typename NodeT>
    static void addEdge(AdjT& adj, NodeT u, NodeT v) {
        EdgePolicy::add(adj[u], v);
    }

    template <typename AdjT, typename NodeT>
    static void removeEdge(AdjT& adj, NodeT u, NodeT v) {
        EdgePolicy::remove(adj[u], v);
    }
};
