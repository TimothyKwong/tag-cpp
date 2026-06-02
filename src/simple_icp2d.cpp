#include "simple_icp2d.hpp"

ICP2D::ICP2D(
    int max_iterations,
    float tolerance
):  
    max_iterations_(max_iterations), 
    tolerance_(tolerance) 
{
    // Constructor implementation
}

ICP2D::Result ICP2D::align(
    const Cloud& source_points, 
    const Cloud& target_points
) {
    Cloud src = source_points;
    const Cloud& tgt = target_points;

    Result result;
    result.transform.setIdentity();

    for (int iter = 0; iter < max_iterations_; ++iter)
    {
        auto matches = findCorrespondences(src, tgt);

        Eigen::Matrix3f dT;
        float error = 0.0f;
        computeTransform(src, tgt, matches, dT, error);

        // Apply dT to src points
        for (auto &p : src)
        {
            Eigen::Vector3f hp(p.x(), p.y(), 1.0f);
            hp = dT * hp;
            p = hp.head<2>();
        }

        // Accumulate transform
        result.transform = dT * result.transform;

        // Check for convergence
        float translation_change = dT.block<2,1>(0,2).norm();
        float rotation_change = std::abs(std::atan2(dT(1,0), dT(0,0)));
        float error_change = std::abs(result.error - error);
        
        result.error = error;
        result.iterations = iter + 1;

        if (translation_change < tolerance_ &&
            rotation_change < tolerance_ &&
            error_change < tolerance_)
        {
            break;
        }
    }

    return result;
}

std::vector<int> ICP2D::findCorrespondences(
    const Cloud &src, 
    const Cloud &tgt
) {
    std::vector<int> indices(src.size());

    for (size_t i = 0; i < src.size(); i++)
    {
        float minDist = std::numeric_limits<float>::max();
        int bestIdx = -1;

        for (size_t j = 0; j < tgt.size(); j++)
        {
            float dist = (src[i] - tgt[j]).squaredNorm();
            if (dist < minDist)
            {
                minDist = dist;
                bestIdx = j;
            }
        }

        indices[i] = bestIdx;
    }

    return indices;
}

void ICP2D::computeTransform(
    const Cloud &src, 
    const Cloud &tgt, 
    const std::vector<int> &matches, 
    Eigen::Matrix3f& T,
    float& mse
) {
    Point src_mean = Point::Zero();
    Point tgt_mean = Point::Zero();
    int count = 0;
    
    for (size_t i = 0; i < src.size(); ++i)
    {
        int idx = matches[i];
        if (idx < 0) continue;
        src_mean += src[i];
        tgt_mean += tgt[idx];
        ++count;
    }

    if (count == 0) 
    {
        T.setIdentity();
        mse = std::numeric_limits<float>::max();
        return;
    }

    src_mean /= count;
    tgt_mean /= count;

    Eigen::Matrix2f W = Eigen::Matrix2f::Zero();
    mse = 0.0f;
    for (size_t i = 0; i < src.size(); ++i)
    {
        int idx = matches[i];
        if (idx < 0) continue;
        Point src_centered = src[i] - src_mean;
        Point tgt_centered = tgt[idx] - tgt_mean;
        W += src_centered * tgt_centered.transpose();
        mse += (src[i] - tgt[idx]).squaredNorm();
    }
    mse /= static_cast<float>(count);

    Eigen::JacobiSVD<Eigen::Matrix2f> svd(W, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix2f R = svd.matrixV() * svd.matrixU().transpose();
    if (R.determinant() < 0)
    {
        Eigen::Matrix2f V = svd.matrixV();
        V.col(1) *= -1;
        R = V * svd.matrixU().transpose();
    }

    Eigen::Vector2f t = tgt_mean - R * src_mean;

    T.setIdentity();
    T.block<2,2>(0,0) = R;
    T.block<2,1>(0,2) = t;
}

float ICP2D::extractTheta(const Eigen::Matrix3f& T) 
{
    return std::atan2(T(1, 0), T(0, 0));  // atan2(sinθ, cosθ)
}

ICP2D::Cloud ICP2D::transform_cloud(
    const ICP2D::Cloud& cloud, 
    const Eigen::Matrix3f& T
) {
    ICP2D::Cloud transformed;
    transformed.reserve(cloud.size());
    
    for (const auto& p : cloud) 
    {
        Eigen::Vector3f pt_h(p.x(), p.y(), 1.0f);
        Eigen::Vector3f pt_trans = T * pt_h;
        transformed.emplace_back(pt_trans.x(), pt_trans.y());
    }

    return transformed;
}
