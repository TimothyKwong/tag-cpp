#pragma once

#include <vector>

template <typename T>
struct Node
{
    T data;
    std::vector<Node<T>*> parents;
    std::vector<Node<T>*> children;

    Node(const T& value) : data(value) {}

    void add(Node<T>* node, std::vector<Node<T>*> Node::*vec) {
        (this->*vec).push_back(node);
    }

    void remove(Node<T>* node, std::vector<Node<T>*> Node::*vec) {
        (this->*vec).erase(std::remove((this->*vec).begin(), (this->*vec).end(), node), (this->*vec).end());
    }

    bool hasChild(Node<T>* child) const {
        return std::find(children.begin(), children.end(), child) != children.end();
    }
};