#include "vehicle_physics.hpp"

/**
 * @brief Apply physics to the vehicle body
 * 
 * @param body The Box2D body representing the vehicle
 * @param linear Desired linear velocity (vx, vy)
 * @param angular Desired angular velocity (wx, wy, wz)
 * @param timestep Time step duration
 * 
 * @return void
 */
void VehiclePhysics::ApplyVehiclePhysics(
    b2Body* body, 
    Vec3 twist,
    float timestep
) {
    ApplyWheelForces(body, twist, timestep);
    ApplyLateralFriction(body, coefficient.lateral_friction);
    ApplyRollingResistance(body, coefficient.rolling_drag);
}

void VehiclePhysics::ApplyLateralFriction(
    b2Body* body, 
    float lateral_friction
) {
    b2Vec2 right = body->GetWorldVector(b2Vec2(0.0f, 1.0f));
    float lateral_vel = b2Dot(right, body->GetLinearVelocity());
    b2Vec2 lateral_impulse = -lateral_friction * lateral_vel * right;
    body->ApplyLinearImpulse(lateral_impulse, body->GetWorldCenter(), true);
}

void VehiclePhysics::ApplyRollingResistance(
    b2Body* body, 
    float drag_coef
) {
    b2Vec2 velocity = body->GetLinearVelocity();
    b2Vec2 drag = -drag_coef * velocity;
    body->ApplyForceToCenter(drag, true);
}