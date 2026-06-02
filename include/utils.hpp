#pragma once

#include <deque>
#include <cstddef>

// Replaceable with Boost C++ library
template<typename T>
class FixedSizeStack 
{
public:
    FixedSizeStack(size_t max_size) : deque_(), max_size_(max_size)
    {
        deque_.clear();
    }

    void push(const T& value) 
    {
        if (deque_.size() == max_size_) { deque_.pop_back(); }
        deque_.push_front(value);
    }

    // Characteristic methods
    size_t size() const { return deque_.size(); }

    // Accessor methods
    T& operator[](size_t i) 
    { 
        if (i >= deque_.size()) throw std::out_of_range("FixedSizeStack index out of range");
        return deque_[i]; 
    }
    const T& operator[](size_t i) const 
    { 
        if (i >= deque_.size()) throw std::out_of_range("FixedSizeStack index out of range");
        return deque_[i]; 
    }

    T* front()
    {
        if (deque_.empty()) return nullptr;
        return &deque_.front();
    }
    const T* front() const
    {
        if (deque_.empty()) return nullptr;
        return &deque_.front();
    }

private:
    std::deque<T> deque_;
    size_t max_size_;
};