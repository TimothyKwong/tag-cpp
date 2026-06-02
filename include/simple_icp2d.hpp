#pragma once
#include <Eigen/Dense>
#include <vector>
#include <limits>
#include <cmath>

class ICP2D
{
public:
    using Point = Eigen::Vector2f;
    using Cloud = std::vector<Point>;

    struct Result 
    {
        Eigen::Matrix3f transform = Eigen::Matrix3f::Identity();
        float error = std::numeric_limits<float>::max();
        int iterations = 0;
    };

    ICP2D(int max_iterations = 25, float tolerance = 1e-4);
    virtual ~ICP2D() = default;

    Result align(const Cloud &source_points, const Cloud &target_points);
    
    template <typename T>
    Cloud hits_to_points(const std::vector<T>& hits) const;

private:
    int max_iterations_;
    float tolerance_;

    std::vector<int> findCorrespondences(
        const Cloud &src, 
        const Cloud &tgt
    );

    void computeTransform(
        const Cloud &src, 
        const Cloud &tgt, 
        const std::vector<int> &matches, 
        Eigen::Matrix3f &T,
        float &mse
    );

    Cloud transform_cloud(
        const Cloud& cloud, 
        const Eigen::Matrix3f& T
    );

    float extractTheta(const Eigen::Matrix3f& T);
};

#include "simple_icp2d.tpp"