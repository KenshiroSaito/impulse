#pragma once

#include "math/vec3.hpp"
#include "physics/collision.hpp"
#include "physics/contact_solver.hpp"
#include "physics/fixed_timestep.hpp"
#include "physics/plane.hpp"
#include "physics/rigid_body.hpp"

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
};

/// All bodies and planes, and the rules that move them. A copy behaves exactly like the original.
class World {
public:
    BodyId add_body(const BodyDef& def);
    void add_plane(const Plane& plane);
    void clear_bodies();
    void set_settings(const WorldSettings& settings);

    /// Advances the simulation by one time step.
    void step();

    [[nodiscard]] std::span<const RigidBody> bodies() const { return bodies_; }
    [[nodiscard]] std::span<const Plane> planes() const { return planes_; }
    [[nodiscard]] const WorldSettings& settings() const { return settings_; }

    /// The contacts of the last step, found before the bodies moved.
    [[nodiscard]] std::span<const Contact> contacts() const { return contacts_; }

private:
    void find_contacts();
    void add_contacts(Contact contact, const Manifold& manifold);
    /// Starts from the impulses of the last step, so that the solver converges over several steps.
    void keep_impulses();

    std::vector<RigidBody> bodies_;
    std::vector<Plane> planes_;
    WorldSettings settings_;
    std::vector<Contact> contacts_;
    std::vector<Contact> last_contacts_; // of the step before
    ContactSolver solver_;
};

/// A hash of the exact poses and velocities of all bodies. Only comparable between runs of the same
/// build on the same platform.
std::uint64_t state_hash(const World& world);

} // namespace impulse::physics
