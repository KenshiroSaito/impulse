#include "physics/contact_solver.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace impulse::physics {

using math::Vec3;

namespace {

/// Any unit vector at a right angle to a unit vector.
Vec3 perpendicular(const Vec3& v) {
    // An axis well away from v, so that the cross product is not close to zero.
    const Vec3 axis = std::abs(v.x) < 0.57F ? Vec3{1.0F, 0.0F, 0.0F} : Vec3{0.0F, 1.0F, 0.0F};
    return math::normalize(math::cross(v, axis));
}

} // namespace

void ContactSolver::prepare(std::span<const RigidBody> bodies, std::span<const Contact> contacts,
                            const Parameters& parameters) {
    friction_ = parameters.friction;
    bodies_.clear();
    for (const RigidBody& body : bodies) {
        bodies_.push_back({.velocity = {body.linear_velocity, body.angular_velocity},
                           .correction = {},
                           .inverse_mass = body.inverse_mass,
                           .inverse_inertia = world_inverse_inertia(body)});
    }
    bodies_.emplace_back();

    constraints_.clear();
    for (const Contact& contact : contacts) {
        constraints_.push_back(make_constraint(bodies, contact, parameters));
    }
}

void ContactSolver::solve(std::span<RigidBody> bodies) {
    assert(bodies.size() + 1 == bodies_.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        bodies_[i].velocity = {bodies[i].linear_velocity, bodies[i].angular_velocity};
    }
    for (int i = 0; i < iterations; ++i) {
        for (Constraint& constraint : constraints_) {
            // Not moving into each other matters most, so it has the last word.
            solve_friction(constraint);
            solve_normal(constraint);
        }
    }
    for (int i = 0; i < iterations; ++i) {
        for (Constraint& constraint : constraints_) {
            solve_correction(constraint);
        }
    }

    for (std::size_t i = 0; i < bodies.size(); ++i) {
        bodies[i].linear_velocity = bodies_[i].velocity.linear;
        bodies[i].angular_velocity = bodies_[i].velocity.angular;
    }
}

namespace {

/// The speed of A relative to B along a row, positive when they separate.
template <typename Row>
float relative_speed(const Row& row, const Velocity& a, const Velocity& b) {
    return math::dot(row.direction, a.linear - b.linear) + math::dot(row.angular_a, a.angular) -
           math::dot(row.angular_b, b.angular);
}

/// Pushes A along the row and B against it.
template <typename Row, typename Body>
void apply(const Row& row, float impulse, const Body& a, const Body& b, Velocity& velocity_a,
           Velocity& velocity_b) {
    velocity_a.linear += row.direction * (impulse * a.inverse_mass);
    velocity_a.angular += a.inverse_inertia * (row.angular_a * impulse);
    velocity_b.linear -= row.direction * (impulse * b.inverse_mass);
    velocity_b.angular -= b.inverse_inertia * (row.angular_b * impulse);
}

} // namespace

ContactSolver::Constraint ContactSolver::make_constraint(std::span<const RigidBody> bodies,
                                                         const Contact& contact,
                                                         const Parameters& parameters) const {
    Constraint constraint;
    constraint.body_a = contact.body_a;
    constraint.body_b = contact.body_b == no_body ? bodies.size() : contact.body_b;
    const SolverBody& a = bodies_[constraint.body_a];
    const SolverBody& b = bodies_[constraint.body_b];

    const Vec3 arm_a = contact.point.position - bodies[constraint.body_a].pose.position;
    const Vec3 arm_b = contact.body_b == no_body
                           ? Vec3{}
                           : contact.point.position - bodies[constraint.body_b].pose.position;
    const Vec3 tangent = perpendicular(contact.point.normal);
    constraint.normal = make_row(a, b, arm_a, arm_b, contact.point.normal);
    constraint.tangent_1 = make_row(a, b, arm_a, arm_b, tangent);
    constraint.tangent_2 = make_row(a, b, arm_a, arm_b, math::cross(contact.point.normal, tangent));

    const float approach_speed = -relative_speed(constraint.normal, a.velocity, b.velocity);
    if (approach_speed > restitution_threshold) {
        constraint.rebound_speed = parameters.restitution * approach_speed;
    }
    constraint.correction_speed =
        correction_rate * std::max(contact.point.depth - slop, 0.0F) / parameters.time_step;
    return constraint;
}

ContactSolver::Row ContactSolver::make_row(const SolverBody& a, const SolverBody& b,
                                           const Vec3& arm_a, const Vec3& arm_b,
                                           const Vec3& direction) const {
    Row row{.direction = direction,
            .angular_a = math::cross(arm_a, direction),
            .angular_b = math::cross(arm_b, direction)};
    const float inverse_effective_mass =
        a.inverse_mass + b.inverse_mass +
        math::dot(row.angular_a, a.inverse_inertia * row.angular_a) +
        math::dot(row.angular_b, b.inverse_inertia * row.angular_b);
    assert(inverse_effective_mass > 0.0F);
    row.effective_mass = 1.0F / inverse_effective_mass;
    return row;
}

void ContactSolver::solve_friction(Constraint& constraint) {
    SolverBody& a = bodies_[constraint.body_a];
    SolverBody& b = bodies_[constraint.body_b];
    Row& row_1 = constraint.tangent_1;
    Row& row_2 = constraint.tangent_2;

    float impulse_1 =
        row_1.impulse - row_1.effective_mass * relative_speed(row_1, a.velocity, b.velocity);
    float impulse_2 =
        row_2.impulse - row_2.effective_mass * relative_speed(row_2, a.velocity, b.velocity);
    // The two directions share one limit, so friction is equally strong in every direction.
    const float limit = friction_ * constraint.normal.impulse;
    const float size = std::sqrt(impulse_1 * impulse_1 + impulse_2 * impulse_2);
    if (size > limit) {
        impulse_1 *= limit / size;
        impulse_2 *= limit / size;
    }
    apply(row_1, impulse_1 - row_1.impulse, a, b, a.velocity, b.velocity);
    apply(row_2, impulse_2 - row_2.impulse, a, b, a.velocity, b.velocity);
    row_1.impulse = impulse_1;
    row_2.impulse = impulse_2;
}

void ContactSolver::solve_normal(Constraint& constraint) {
    SolverBody& a = bodies_[constraint.body_a];
    SolverBody& b = bodies_[constraint.body_b];
    Row& row = constraint.normal;
    const float speed = relative_speed(row, a.velocity, b.velocity);
    // Only the total has to push, so a later iteration can take back part of an earlier one.
    const float impulse =
        std::max(row.impulse + row.effective_mass * (constraint.rebound_speed - speed), 0.0F);
    apply(row, impulse - row.impulse, a, b, a.velocity, b.velocity);
    row.impulse = impulse;
}

void ContactSolver::solve_correction(Constraint& constraint) {
    SolverBody& a = bodies_[constraint.body_a];
    SolverBody& b = bodies_[constraint.body_b];
    const Row& row = constraint.normal;
    // Bodies that already separate fast enough need no help.
    const float speed = relative_speed(row, a.correction, b.correction) +
                        std::max(relative_speed(row, a.velocity, b.velocity), 0.0F);
    const float impulse = std::max(constraint.correction_impulse +
                                       row.effective_mass * (constraint.correction_speed - speed),
                                   0.0F);
    apply(row, impulse - constraint.correction_impulse, a, b, a.correction, b.correction);
    constraint.correction_impulse = impulse;
}

} // namespace impulse::physics
