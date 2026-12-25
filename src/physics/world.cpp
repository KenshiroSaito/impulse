#include "physics/world.hpp"

#include "physics/collision.hpp"

#include <array>
#include <bit>
#include <cassert>
#include <optional>
#include <variant>

namespace impulse::physics {

BodyId World::add_body(const BodyDef& def) {
    bodies_.push_back(make_body(def));
    return static_cast<BodyId>(bodies_.size() - 1);
}

void World::add_plane(const Plane& plane) {
    planes_.push_back(plane);
}

void World::set_settings(const WorldSettings& settings) {
    assert(settings.time_step > 0.0F);
    settings_ = settings;
}

void World::step() {
    const float seconds = settings_.time_step;
    find_contacts();
    solver_.prepare(bodies_, contacts_,
                    {.restitution = settings_.restitution,
                     .friction = settings_.friction,
                     .time_step = seconds});
    for (RigidBody& body : bodies_) {
        if (!body.is_static()) {
            body.linear_velocity += settings_.gravity * seconds;
        }
    }
    solver_.solve(bodies_);
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        RigidBody& body = bodies_[i];
        body.previous_pose = body.pose;
        if (!body.is_static()) {
            const Velocity& correction = solver_.correction(static_cast<BodyId>(i));
            body.pose = integrate(body.pose, body.linear_velocity + correction.linear,
                                  body.angular_velocity + correction.angular, seconds);
        }
    }
}

void World::find_contacts() {
    // Compares every pair, in the order of the body IDs. M3 replaces this with a broad phase.
    contacts_.clear();
    const auto count = static_cast<BodyId>(bodies_.size());
    for (BodyId a = 0; a < count; ++a) {
        const RigidBody& body_a = bodies_[a];
        const auto* sphere_a = std::get_if<Sphere>(&body_a.shape);
        if (sphere_a == nullptr) {
            continue; // boxes do not collide until M2
        }
        if (!body_a.is_static()) {
            for (const Plane& plane : planes_) {
                if (const auto point =
                        collide_sphere_plane(body_a.pose.position, sphere_a->radius, plane)) {
                    contacts_.push_back({.body_a = a, .body_b = no_body, .point = *point});
                }
            }
        }
        for (BodyId b = a + 1; b < count; ++b) {
            const RigidBody& body_b = bodies_[b];
            const auto* sphere_b = std::get_if<Sphere>(&body_b.shape);
            if (sphere_b == nullptr || (body_a.is_static() && body_b.is_static())) {
                continue;
            }
            if (const auto point = collide_spheres(body_a.pose.position, sphere_a->radius,
                                                   body_b.pose.position, sphere_b->radius)) {
                contacts_.push_back({.body_a = a, .body_b = b, .point = *point});
            }
        }
    }
}

std::uint64_t state_hash(const World& world) {
    std::uint64_t hash = 0xcbf29ce484222325U; // FNV-1a, one float at a time
    for (const RigidBody& body : world.bodies()) {
        const math::Vec3& p = body.pose.position;
        const math::Quaternion& q = body.pose.orientation;
        const math::Vec3& v = body.linear_velocity;
        const math::Vec3& w = body.angular_velocity;
        for (const float value :
             std::array{p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z}) {
            hash = (hash ^ std::bit_cast<std::uint32_t>(value)) * 0x100000001b3U;
        }
    }
    return hash;
}

} // namespace impulse::physics
