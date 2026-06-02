#include "vehicle_physics_omni.hpp"

/**
 * @brief Apply forces to achieve desired linear and angular velocities
 * 
 * @param body The Box2D body representing the vehicle
 * @param linear Desired linear velocity (vx, vy)
 * @param angular Desired angular velocity (wx, wy, wz)
 * @param dt Time step duration
 * 
 * @return void
 * 
 * @note Simplification of force model on vehicles.
 */
void OmniPhysics::ApplyWheelForces(
    b2Body* body, 
    Vec3 twist, 
    float dt
) {
    b2Vec2 forward = body->GetWorldVector(b2Vec2(1.0f, 0.0f));
    b2Vec2 right   = body->GetWorldVector(b2Vec2(0.0f, 1.0f));

    // Decompose velocity into forward and lateral components
    float forward_vel = b2Dot(forward, body->GetLinearVelocity());
    float lateral_vel = b2Dot(right, body->GetLinearVelocity());

    // Compute the required acceleration to reach the desired velocity
    float accel_forward = (twist.x - forward_vel) / dt;
    float accel_lateral = (twist.y - lateral_vel) / dt;

    // Force in world frame
    float mass = body->GetMass();
    b2Vec2 force = {mass * accel_forward * forward.x, mass * accel_forward * forward.y};
    body->ApplyForceToCenter(force, true);

    // Apply lateral friction to counteract side-slipping
    b2Vec2 lateral_force = {mass * accel_lateral * right.x, mass * accel_lateral * right.y};
    body->ApplyForceToCenter(lateral_force, true);

    // Angular force (torque) around z-axis
    float current_angular_vel = body->GetAngularVelocity();
    float angular_accel = (twist.z - current_angular_vel) / dt;

    float inertia = body->GetInertia();
    float torque = inertia * angular_accel;
    body->ApplyTorque(torque, true);
}