#include "kalman_filter_extended.hpp"

/**
 * @brief Predict the next global state and uncertainty
 * @param belief The current belief state
 * @param linear The linear velocity vector
 * @param angular The angular velocity vector
 * @param dt The time step for prediction
 * @returns void
 */
void ExtendedKalmanFilter::Predict(
    AgentBeliefState& belief,
    const Vec3& control,
    const float dt
) {
    Vec3  mu = {belief.position.x, belief.position.y, belief.orientation};
    Mat3x3 P = belief.P;

    float vx = control.x;
    float vy = control.y;
    float wz = control.z;

    float c = std::cos(mu.z);
    float s = std::sin(mu.z);

    // Extended Kalman filter assumptions:
    // The state transition can be nonlinear
    // The state transition is stochastic
    // The control input can be nonlinear
    // The process noise is Gaussian with zero mean
    // The measurement noise is Gaussian with zero mean

    // Prediction equations:
    // μ' = Fμ + Bu
    // Σ' = FΣF^T + LQuL^T

    // μ ​≈ 1/N ∑(x(i))

    // F is Jacobian of the state transition matrix
    // B is the control input transition matrix
    // u is the control input vector
    // Σ is the state covariance matrix
    // μ is the expected state
    // μ' is the updated state
    // Σ' is the updated state covariance matrix
    // Q is the process noise covariance matrix
    // Qu is the control noise covariance matrix
    // L is the process noise matrix

    // State transition matrix
    // x' = x + vx * cos(ϴ) * dt - vy * sin(ϴ) * dt
    // y' = y + vx * sin(ϴ) * dt + vy * cos(ϴ) * dt
    // ϴ' = ϴ + wz * dt
    Mat3x3 F = {
        {1.0f, 0.0f, -vx * s * dt + vy * c * dt},
        {0.0f, 1.0f,  vx * c * dt + vy * s * dt},
        {0.0f, 0.0f, 1.0f}
    };

    // Control input matrix
    // [cos(ϴ) * dt, -sin(ϴ) * dt, 0.0f]
    // [sin(ϴ) * dt,  cos(ϴ) * dt, 0.0f]
    // [0.0f,         0.0f,        dt]
    Mat3x3 B = {
        {c * dt, -s * dt, 0.0f},
        {s * dt,  c * dt, 0.0f},
        {0.0f,    0.0f,   dt}
    };

    // Update state matrix
    // μ′ = Fμ + Bu
    Vec3 u = {vx, vy, wz};
    mu = F * mu + B * u;

    // Process noise covariance matrix
    // Q = L * Qu * L^T
    Mat3x3 L = {
        {c * dt, -s * dt, 0.0f},
        {s * dt,  c * dt, 0.0f},
        {0.0f,    0.0f,   dt}
    };

    auto sigma = [&](float v) { return 0.0f + 0.1f * std::abs(v); };
    float sigma_vx = sigma(vx);
    float sigma_vy = sigma(vy);
    float sigma_wz = sigma(wz);

    Mat3x3 Qu = Mat3x3::identity();
    Qu.m[0][0] = sigma_vx * sigma_vx;
    Qu.m[1][1] = sigma_vy * sigma_vy;
    Qu.m[2][2] = sigma_wz * sigma_wz;
    
    Mat3x3 Q = L * Qu * L.transpose();

    // Covariance prediction 
    // Σ' = F * Σ * F^T + Q
    P = F * P * F.transpose() + Q;

    // Update belief variables
    belief.mu = mu;
    belief.P = P;

    belief.position.x = mu.x;
    belief.position.y = mu.y;
    belief.orientation = mu.z;

    belief.velocity.x = vx;
    belief.velocity.y = vy;

    belief.angular_velocity.x = 0.0f;
    belief.angular_velocity.y = 0.0f;
    belief.angular_velocity.z = wz;
}

/**
 * @brief Correct the state estimate using a measurement
 * @param belief The current belief state
 * @param measurement The measurement vector
 * @param measurement_noise The measurement noise covariance
 * @returns void
 */
void ExtendedKalmanFilter::Correct(
    AgentBeliefState& belief,
    AgentBeliefState& prev_belief,
    const Vec3& measurement,
    const Mat3x3& measurement_noise,
    const float dt
) {
    Vec3  mu = belief.mu;
    Vec3  mu_prev = prev_belief.mu;
    Mat3x3 P = belief.P;

    float dx = mu.x - mu_prev.x;
    float dy = mu.y - mu_prev.y;
    float q = dx*dx + dy*dy;
    Mat3x3 H = {
        {dx / std::sqrt(q), dy / std::sqrt(q), 0.0f},
        {-dy / q,           dx / q,            -1.0f},
        {0.0f,              0.0f,              1.0f}
    };

    // Innovation
    // How far off is prediction (z) from expected measurement (H * mu)?
    // y = z - Hμ
    // y is the innovation / residual
    // z is the measurement vector
    // H is the measurement matrix (3x2 for position)
    // μ is the predicted state mean (3x1)
    Vec3 z = measurement;
    Vec3 y = z - H * mu;

    // Innovation covariance
    // Covariance is the uncertainty(variance) in the measurement
    // S = H * P * H^T + R
    // R is the measurement noise covariance matrix
    // P is the predicted state covariance (3x3)
    // R is the measurement noise covariance (2x2)
    Mat3x3 R = measurement_noise;
    Mat3x3 S = H * P * H.transpose() + R;

    // Kalman gain
    // K = P * H^T * S^-1
    // K = P * H^T * (H * P * H^T + R)^-1
    // K is how much the measurement residual should affect the state
    Mat3x3 PHt = P * H.transpose();
    Mat3x3 K = Mat3x3::SolveLinearSystem(S, PHt);

    // State update
    // μ' = μ + K * (z - Hμ)
    // μ' is the predicted state mean
    // K * y is the measurement correction term
    mu = mu + (K * y);

    // Covariance estimate update
    // P = (I - K * H) * P
    Mat3x3 I = Mat3x3::identity();
    P = (I - K * H) * P * (I - K * H).transpose() + K * R * K.transpose();

    // Update belief variables
    belief.mu = mu;
    belief.P = P;

    belief.position.x = mu.x;
    belief.position.y = mu.y;
    belief.orientation = mu.z;

    belief.velocity.x = (mu.x - prev_belief.position.x) / dt;
    belief.velocity.y = (mu.y - prev_belief.position.y) / dt;

    belief.angular_velocity.x = (mu.x - prev_belief.position.x) / dt;
    belief.angular_velocity.y = (mu.y - prev_belief.position.y) / dt;
    belief.angular_velocity.z = (mu.z - prev_belief.orientation) / dt;
}