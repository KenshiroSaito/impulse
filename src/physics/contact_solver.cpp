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
    groups_.clear();
    const auto same_manifold = [](const Contact& a, const Contact& b) {
        return a.body_a == b.body_a && a.body_b == b.body_b && a.plane == b.plane;
    };
    for (std::size_t first = 0; first < contacts.size();) {
        std::size_t size = 1;
        while (size < Manifold::max_points && first + size < contacts.size() &&
               same_manifold(contacts[first], contacts[first + size])) {
            ++size;
        }
        groups_.push_back(make_group(first, size));
        first += size;
    }
}

void ContactSolver::solve(std::span<RigidBody> bodies) {
    assert(bodies.size() + 1 == bodies_.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        bodies_[i].velocity = {bodies[i].linear_velocity, bodies[i].angular_velocity};
    }
    for (const Constraint& constraint : constraints_) {
        warm_start(constraint);
    }
    for (int i = 0; i < iterations; ++i) {
        for (const Group& group : groups_) {
            for (std::size_t j = 0; j < group.size; ++j) {
                solve_friction(constraints_[group.first + j]);
            }
            // Not moving into each other matters most, so it has the last word.
            solve_normals(group);
        }
    }
    for (int i = 0; i < iterations; ++i) {
        for (const Group& group : groups_) {
            solve_corrections(group);
        }
    }

    for (std::size_t i = 0; i < bodies.size(); ++i) {
        bodies[i].linear_velocity = bodies_[i].velocity.linear;
        bodies[i].angular_velocity = bodies_[i].velocity.angular;
    }
}

void ContactSolver::store_impulses(std::span<Contact> contacts) const {
    assert(contacts.size() == constraints_.size());
    for (std::size_t i = 0; i < contacts.size(); ++i) {
        const Constraint& constraint = constraints_[i];
        contacts[i].normal_impulse = constraint.normal.impulse;
        contacts[i].friction_impulse =
            constraint.tangent_1.direction * constraint.tangent_1.impulse +
            constraint.tangent_2.direction * constraint.tangent_2.impulse;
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
    constraint.normal.impulse = contact.normal_impulse;
    constraint.tangent_1.impulse =
        math::dot(contact.friction_impulse, constraint.tangent_1.direction);
    constraint.tangent_2.impulse =
        math::dot(contact.friction_impulse, constraint.tangent_2.direction);

    const float approach_speed = -relative_speed(constraint.normal, a.velocity, b.velocity);
    if (approach_speed > restitution_threshold) {
        constraint.target_speed = parameters.restitution * approach_speed;
    } else if (contact.point.depth < 0.0F) {
        constraint.target_speed = contact.point.depth / parameters.time_step; // closes the gap
    }
    constraint.correction_speed =
        correction_rate * std::max(contact.point.depth - slop, 0.0F) / parameters.time_step;
    return constraint;
}

namespace {

/// Four points on a plane share a load in more than one way, so their matrix has no inverse. A
/// slightly larger diagonal gives the solution that changes the impulses least. The next iteration
/// removes the small error that this leaves.
template <typename Matrix>
Matrix regularized_inverse(Matrix matrix, std::size_t size) {
    float mean = 0.0F;
    for (std::size_t i = 0; i < size; ++i) {
        mean += matrix[i][i] / static_cast<float>(size);
    }
    Matrix inverse{};
    for (std::size_t i = 0; i < size; ++i) {
        matrix[i][i] += 1e-3F * mean;
        inverse[i][i] = 1.0F;
    }
    // Gauss-Jordan elimination. The matrix is positive definite, so it needs no pivoting.
    for (std::size_t pivot = 0; pivot < size; ++pivot) {
        const float scale = 1.0F / matrix[pivot][pivot];
        for (std::size_t j = 0; j < size; ++j) {
            matrix[pivot][j] *= scale;
            inverse[pivot][j] *= scale;
        }
        for (std::size_t i = 0; i < size; ++i) {
            const float factor = i == pivot ? 0.0F : matrix[i][pivot];
            for (std::size_t j = 0; j < size; ++j) {
                matrix[i][j] -= factor * matrix[pivot][j];
                inverse[i][j] -= factor * inverse[pivot][j];
            }
        }
    }
    return inverse;
}

} // namespace

ContactSolver::Group ContactSolver::make_group(std::size_t first, std::size_t size) const {
    Group group{.first = first, .size = size};
    const SolverBody& a = bodies_[constraints_[first].body_a];
    const SolverBody& b = bodies_[constraints_[first].body_b];
    for (std::size_t i = 0; i < size; ++i) {
        const Row& row = constraints_[first + i].normal;
        for (std::size_t j = 0; j < size; ++j) {
            const Row& other = constraints_[first + j].normal;
            group.response[i][j] =
                math::dot(row.direction, other.direction) * (a.inverse_mass + b.inverse_mass) +
                math::dot(row.angular_a, a.inverse_inertia * other.angular_a) +
                math::dot(row.angular_b, b.inverse_inertia * other.angular_b);
        }
    }
    group.inverse = regularized_inverse(group.response, size);
    return group;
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

void ContactSolver::warm_start(const Constraint& constraint) {
    SolverBody& a = bodies_[constraint.body_a];
    SolverBody& b = bodies_[constraint.body_b];
    for (const Row* row : {&constraint.normal, &constraint.tangent_1, &constraint.tangent_2}) {
        apply(*row, row->impulse, a, b, a.velocity, b.velocity);
    }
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

void ContactSolver::solve_normals(const Group& group) {
    PointValues impulses{};
    PointValues missing_speeds{};
    for (std::size_t i = 0; i < group.size; ++i) {
        const Constraint& constraint = constraints_[group.first + i];
        impulses[i] = constraint.normal.impulse;
        missing_speeds[i] = constraint.target_speed -
                            relative_speed(constraint.normal, bodies_[constraint.body_a].velocity,
                                           bodies_[constraint.body_b].velocity);
    }
    impulses = solve_group(group, impulses, missing_speeds);
    for (std::size_t i = 0; i < group.size; ++i) {
        Constraint& constraint = constraints_[group.first + i];
        SolverBody& a = bodies_[constraint.body_a];
        SolverBody& b = bodies_[constraint.body_b];
        apply(constraint.normal, impulses[i] - constraint.normal.impulse, a, b, a.velocity,
              b.velocity);
        constraint.normal.impulse = impulses[i];
    }
}

void ContactSolver::solve_corrections(const Group& group) {
    PointValues impulses{};
    PointValues missing_speeds{};
    for (std::size_t i = 0; i < group.size; ++i) {
        const Constraint& constraint = constraints_[group.first + i];
        const SolverBody& a = bodies_[constraint.body_a];
        const SolverBody& b = bodies_[constraint.body_b];
        impulses[i] = constraint.correction_impulse;
        // Bodies that already separate fast enough need no help.
        missing_speeds[i] =
            constraint.correction_speed -
            relative_speed(constraint.normal, a.correction, b.correction) -
            std::max(relative_speed(constraint.normal, a.velocity, b.velocity), 0.0F);
    }
    impulses = solve_group(group, impulses, missing_speeds);
    for (std::size_t i = 0; i < group.size; ++i) {
        Constraint& constraint = constraints_[group.first + i];
        SolverBody& a = bodies_[constraint.body_a];
        SolverBody& b = bodies_[constraint.body_b];
        apply(constraint.normal, impulses[i] - constraint.correction_impulse, a, b, a.correction,
              b.correction);
        constraint.correction_impulse = impulses[i];
    }
}

/// Returns the new total impulses. Only the totals have to push, so a later iteration can take back
/// part of an earlier one.
ContactSolver::PointValues ContactSolver::solve_group(const Group& group,
                                                      const PointValues& impulses,
                                                      const PointValues& missing_speeds) {
    // Usually all points carry load. Solving for them at once favours none of them, so a box that
    // lies flat stays flat.
    PointValues result = impulses;
    bool all_push = true;
    for (std::size_t i = 0; i < group.size; ++i) {
        for (std::size_t j = 0; j < group.size; ++j) {
            result[i] += group.inverse[i][j] * missing_speeds[j];
        }
        all_push = all_push && result[i] >= 0.0F;
    }
    if (all_push) {
        return result;
    }

    // Some points would have to pull. Going through them one after the other finds out which.
    result = impulses;
    for (std::size_t i = 0; i < group.size; ++i) {
        float missing_speed = missing_speeds[i];
        for (std::size_t j = 0; j < i; ++j) {
            missing_speed -= group.response[i][j] * (result[j] - impulses[j]);
        }
        result[i] = std::max(result[i] + missing_speed / group.response[i][i], 0.0F);
    }
    return result;
}

} // namespace impulse::physics
