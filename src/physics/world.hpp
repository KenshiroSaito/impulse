#pragma once

#include "math/vec3.hpp"
#include "physics/aabb_tree.hpp"
#include "physics/broad_phase.hpp"
#include "physics/collision.hpp"
#include "physics/contact_solver.hpp"
#include "physics/fixed_timestep.hpp"
#include "physics/plane.hpp"
#include "physics/rigid_body.hpp"
#include "physics/step_times.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace impulse::physics {

/// Restitution and friction apply to every contact.
struct WorldSettings {
    math::Vec3 gravity{0.0F, -9.81F, 0.0F};
    float restitution = 0.5F; // 0 to 1
    float friction = 0.5F;    // at least 0
    float time_step = FixedTimestep::default_step;
    bool sleeping = true; // whether bodies at rest are left out of the simulation
};

/// All bodies and planes, and the rules that move them. A copy behaves exactly like the original.
///
/// Bodies that touch form an island. When all bodies of an island have hardly moved for a while,
/// the island falls asleep: its bodies stay exactly where they are and cost almost no time. It
/// wakes up as a whole when an active body touches it, when an impulse is applied to one of its
/// bodies, or when the settings, planes or static bodies change.
class World {
public:
    /// The largest speed of any point of a body that counts as still. In m/s.
    static constexpr float still_speed = 0.05F;
    /// How long all bodies of an island must be still before it falls asleep. In seconds.
    static constexpr float sleep_delay = 0.5F;

    BodyId add_body(const BodyDef& def);
    void add_plane(const Plane& plane);
    void clear_bodies();
    void set_settings(const WorldSettings& settings);
    /// Pushes a body at a point in world space. The impulse is in N s. Static bodies do not react.
    void apply_impulse(BodyId body, const math::Vec3& impulse, const math::Vec3& point);

    /// Advances the simulation by one time step.
    void step();

    [[nodiscard]] std::span<const RigidBody> bodies() const { return bodies_; }
    [[nodiscard]] std::span<const Plane> planes() const { return planes_; }
    [[nodiscard]] const WorldSettings& settings() const { return settings_; }

    /// The contacts of the last step, found before the bodies moved. Includes those of sleeping
    /// bodies.
    [[nodiscard]] std::span<const Contact> contacts() const { return contacts_; }

    /// The smallest ID in the island of each body, as of the last step.
    [[nodiscard]] std::span<const BodyId> islands() const { return islands_; }

    /// The tree that found the bodies that are close to each other in the last step.
    [[nodiscard]] const AabbTree& tree() const { return broad_phase_.tree(); }

    /// How long the last step took.
    [[nodiscard]] const StepTimes& step_times() const { return step_times_; }

private:
    struct Island {
        bool active = false; // whether any body is awake
        bool still = true;   // whether all bodies have been awake and still for long enough
    };

    void wake_all();
    /// Collides the bodies of these pairs, and active bodies with the planes.
    void find_contacts(std::span<const BodyPair> pairs);
    void add_contacts(Contact contact, const Manifold& manifold);
    /// Starts from the impulses of the last step, so that the solver converges over several steps.
    void keep_impulses();
    /// Lets islands fall asleep or wake up as a whole.
    void update_sleep();
    void solve_contacts();
    void move_bodies();

    std::vector<RigidBody> bodies_;
    std::vector<Plane> planes_;
    WorldSettings settings_;
    BroadPhase broad_phase_;
    std::vector<Contact> contacts_;
    std::vector<Contact> last_contacts_;   // of the step before
    std::vector<Contact> active_contacts_; // those of bodies that are awake
    std::vector<BodyId> islands_;
    std::vector<Island> island_states_; // at the index of the smallest ID in the island
    ContactSolver solver_;
    StepTimes step_times_;
};

/// A hash of the exact poses and velocities of all bodies. Only comparable between runs of the same
/// build on the same platform.
std::uint64_t state_hash(const World& world);

} // namespace impulse::physics
