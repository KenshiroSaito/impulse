#pragma once

#include "math/mat3.hpp"
#include "math/vec3.hpp"
#include "physics/collision.hpp"
#include "physics/rigid_body.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace impulse::physics {

/// The index of a body in its world. Bodies keep their index.
using BodyId = std::uint32_t;

/// Stands for the planes, which are not bodies and never move.
inline constexpr BodyId no_body = std::numeric_limits<BodyId>::max();

struct Contact {
    BodyId body_a = no_body;
    BodyId body_b = no_body; // no_body when A touches a plane
    std::uint32_t plane = 0; // the index of that plane
    ContactPoint point;
    /// What the solver found for this step, in N s on A. It starts from the values given to
    /// prepare(), so passing on those of the last step lets it converge over several steps.
    float normal_impulse = 0.0F;
    math::Vec3 friction_impulse{}; // at a right angle to the normal
};

struct Velocity {
    math::Vec3 linear;
    math::Vec3 angular;
};

/// Finds impulses that stop bodies from moving into each other, with restitution and Coulomb
/// friction (sequential impulses).
class ContactSolver {
public:
    static constexpr int iterations = 10;
    /// Slower impacts do not bounce, so that resting bodies stay at rest. In m/s.
    static constexpr float restitution_threshold = 1.0F;
    /// The part of the overlap beyond the slop that is removed per step.
    static constexpr float correction_rate = 0.2F;
    /// Overlap that is tolerated, so that resting contacts persist. In metres.
    static constexpr float slop = 0.005F;

    struct Parameters {
        float restitution = 0.0F;
        float friction = 0.0F;
        float time_step = 0.0F;
    };

    /// Call this before gravity changes the velocities: a bounce returns the speed of the impact,
    /// and including the gravity of this step would add energy to every bounce. At least one body
    /// of each contact must not be static. The contacts of a manifold must follow each other.
    void prepare(std::span<const RigidBody> bodies, std::span<const Contact> contacts,
                 const Parameters& parameters);

    /// Changes the velocities of the bodies given to prepare().
    void solve(std::span<RigidBody> bodies);

    /// Writes the impulses of solve() to the contacts given to prepare().
    void store_impulses(std::span<Contact> contacts) const;

    /// The extra velocity that moves a body out of overlap during this step (split impulse). It
    /// must be used for the pose only and then forgotten, so that it does not add kinetic energy.
    [[nodiscard]] const Velocity& correction(BodyId body) const { return bodies_[body].correction; }

private:
    struct SolverBody {
        Velocity velocity;
        Velocity correction;
        float inverse_mass = 0.0F;
        math::Mat3 inverse_inertia; // in world space
    };

    /// One direction in which a contact can push its bodies apart or hold them back.
    struct Row {
        math::Vec3 direction;
        math::Vec3 angular_a; // arm_a x direction
        math::Vec3 angular_b;
        float effective_mass = 0.0F;
        float impulse = 0.0F; // the total so far
    };

    struct Constraint {
        std::size_t body_a = 0;
        std::size_t body_b = 0;
        Row normal;
        Row tangent_1;
        Row tangent_2;
        float target_speed = 0.0F; // of A relative to B along the normal
        float correction_speed = 0.0F;
        float correction_impulse = 0.0F;
    };

    /// One value for each point of a manifold.
    using PointValues = std::array<float, Manifold::max_points>;

    /// The constraints of one manifold. Their normal impulses are found together, because one after
    /// the other they would tilt a box that lies flat.
    struct Group {
        std::size_t first = 0; // index of a constraint
        std::size_t size = 0;
        /// How much an impulse at point j changes the speed along the normal at point i.
        std::array<PointValues, Manifold::max_points> response{};
        /// The impulse at point i for a change of the speed at point j.
        std::array<PointValues, Manifold::max_points> inverse{};
    };

    [[nodiscard]] Constraint make_constraint(std::span<const RigidBody> bodies,
                                             const Contact& contact,
                                             const Parameters& parameters) const;
    [[nodiscard]] Group make_group(std::size_t first, std::size_t size) const;
    [[nodiscard]] Row make_row(const SolverBody& a, const SolverBody& b, const math::Vec3& arm_a,
                               const math::Vec3& arm_b, const math::Vec3& direction) const;
    void warm_start(const Constraint& constraint);
    void solve_friction(Constraint& constraint);
    void solve_normals(const Group& group);
    void solve_corrections(const Group& group);
    static PointValues solve_group(const Group& group, const PointValues& impulses,
                                   const PointValues& missing_speeds);

    std::vector<SolverBody> bodies_; // the last one stands for the planes
    std::vector<Constraint> constraints_;
    std::vector<Group> groups_;
    float friction_ = 0.0F;
};

} // namespace impulse::physics
