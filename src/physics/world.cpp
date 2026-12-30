#include "physics/world.hpp"

#include "physics/collision.hpp"
#include "physics/islands.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstddef>
#include <iterator>
#include <tuple>
#include <utility>

namespace impulse::physics {

BodyId World::add_body(const BodyDef& def) {
    const auto id = static_cast<BodyId>(bodies_.size());
    bodies_.push_back(make_body(def));
    islands_.push_back(id);
    if (bodies_.back().is_static()) {
        wake_all(); // contacts between static and sleeping bodies are not looked for
    }
    return id;
}

void World::add_plane(const Plane& plane) {
    planes_.push_back(plane);
    wake_all();
}

void World::clear_bodies() {
    bodies_.clear();
    islands_.clear();
    contacts_.clear(); // their impulses belong to the bodies that are gone
}

void World::set_settings(const WorldSettings& settings) {
    assert(settings.time_step > 0.0F);
    // The impulse of a resting contact is its force times the time step.
    const float ratio = settings.time_step / settings_.time_step;
    for (Contact& contact : contacts_) {
        contact.normal_impulse *= ratio;
        contact.friction_impulse *= ratio;
    }
    settings_ = settings;
    wake_all();
}

namespace {

void wake(RigidBody& body) {
    body.asleep = false;
    body.still_seconds = 0.0F;
}

void fall_asleep(RigidBody& body) {
    body.asleep = true;
    body.linear_velocity = {};
    body.angular_velocity = {};
}

} // namespace

void World::wake_all() {
    std::ranges::for_each(bodies_, wake);
}

void World::apply_impulse(BodyId body, const math::Vec3& impulse, const math::Vec3& point) {
    assert(body < bodies_.size());
    RigidBody& target = bodies_[body];
    target.linear_velocity += impulse * target.inverse_mass;
    target.angular_velocity +=
        world_inverse_inertia(target) * math::cross(point - target.pose.position, impulse);
    wake(target); // the next step wakes the rest of its island
}

void World::step() {
    if (std::ranges::none_of(bodies_, &RigidBody::is_active)) {
        return;
    }
    std::swap(contacts_, last_contacts_);
    find_contacts();
    keep_impulses();
    // Before the bodies move, so that the contacts of sleeping bodies fit their poses exactly.
    update_sleep();
    solve_contacts();
    move_bodies();
}

void World::find_contacts() {
    contacts_.clear();
    const auto can_move = [&](BodyId body) { return body != no_body && bodies_[body].is_active(); };
    // Bodies that do not move keep their contacts. The pairs come in the same order as in the last
    // step, so the next contact to keep is always known.
    auto kept = last_contacts_.cbegin();
    const auto skip_active = [&] {
        while (kept != last_contacts_.cend() &&
               (can_move(kept->body_a) || can_move(kept->body_b))) {
            ++kept;
        }
    };
    skip_active();
    const auto keep_contacts = [&](BodyId a, BodyId b) {
        while (kept != last_contacts_.cend() && kept->body_a == a && kept->body_b == b) {
            contacts_.push_back(*kept);
            ++kept;
            skip_active();
        }
    };

    // Compares every pair, in the order of the body IDs. M3 replaces this with a broad phase.
    const auto count = static_cast<BodyId>(bodies_.size());
    for (BodyId a = 0; a < count; ++a) {
        const RigidBody& body_a = bodies_[a];
        if (body_a.asleep) {
            keep_contacts(a, no_body);
        } else if (!body_a.is_static()) {
            for (std::uint32_t plane = 0; plane < planes_.size(); ++plane) {
                add_contacts({.body_a = a, .body_b = no_body, .plane = plane, .point = {}},
                             collide(body_a.shape, body_a.pose, planes_[plane]));
            }
        }
        const float radius_a = bounding_radius(body_a.shape);
        for (BodyId b = a + 1; b < count; ++b) {
            const RigidBody& body_b = bodies_[b];
            if (!body_a.is_active() && !body_b.is_active()) {
                keep_contacts(a, b);
                continue;
            }
            const float reach = radius_a + bounding_radius(body_b.shape);
            if (math::length_squared(body_a.pose.position - body_b.pose.position) <=
                reach * reach) {
                add_contacts({.body_a = a, .body_b = b, .plane = 0, .point = {}},
                             collide(body_a.shape, body_a.pose, body_b.shape, body_b.pose));
            }
        }
    }
}

void World::add_contacts(Contact contact, const Manifold& manifold) {
    for (const ContactPoint& point : manifold.points()) {
        contact.point = point;
        contacts_.push_back(contact);
    }
}

namespace {

/// The point of the last step that is the same as this one, or null. The bodies have moved by
/// `movement` since then.
const Contact* find_last(std::span<const Contact> last, const ContactPoint& point,
                         const math::Vec3& movement) {
    const auto same = std::ranges::find_if(
        last, [&](const Contact& contact) { return contact.point.feature == point.feature; });
    if (same != last.end()) {
        return &*same;
    }
    // Where two corners meet, the feature can change although the point hardly moves.
    constexpr float near = 0.05F; // metres
    const Contact* nearest = nullptr;
    float smallest = near * near;
    for (const Contact& contact : last) {
        const float distance =
            math::length_squared(contact.point.position + movement - point.position);
        if (distance < smallest) {
            nearest = &contact;
            smallest = distance;
        }
    }
    return nearest;
}

} // namespace

void World::keep_impulses() {
    const auto pair = [](const Contact& contact) {
        // In find_contacts(), A meets the planes before the other bodies.
        return std::tuple(contact.body_a, contact.body_b != no_body, contact.plane, contact.body_b);
    };
    // Both lists are in the order of the pairs, so one pass through them is enough.
    auto last = last_contacts_.begin();
    for (auto first = contacts_.begin(); first != contacts_.end();) {
        const auto current = pair(*first);
        const auto is_other = [&](const Contact& contact) { return pair(contact) != current; };
        const auto end = std::find_if(first, contacts_.end(), is_other);
        last = std::find_if(last, last_contacts_.end(),
                            [&](const Contact& contact) { return pair(contact) >= current; });
        const auto last_end = std::find_if(last, last_contacts_.end(), is_other);
        const RigidBody& body = bodies_[first->body_a];
        const math::Vec3 movement = body.pose.position - body.previous_pose.position;
        for (; first != end; ++first) {
            if (const Contact* same = find_last({last, last_end}, first->point, movement)) {
                first->normal_impulse = same->normal_impulse;
                first->friction_impulse = same->friction_impulse;
            }
        }
        last = last_end;
    }
}

void World::update_sleep() {
    find_islands(bodies_, contacts_, islands_);
    island_states_.assign(bodies_.size(), {});
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        const RigidBody& body = bodies_[i];
        Island& island = island_states_[islands_[i]];
        island.active = island.active || body.is_active();
        island.still = island.still && body.is_active() && body.still_seconds >= sleep_delay;
    }
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        RigidBody& body = bodies_[i];
        const Island& island = island_states_[islands_[i]];
        if (body.asleep && island.active) {
            wake(body);
        } else if (island.still && settings_.sleeping) {
            fall_asleep(body);
        }
    }
}

void World::solve_contacts() {
    const auto is_active = [&](const Contact& contact) {
        // Either all bodies of an island are awake or none.
        return bodies_[contact.body_a].is_active() ||
               (contact.body_b != no_body && bodies_[contact.body_b].is_active());
    };
    active_contacts_.clear();
    std::ranges::copy_if(contacts_, std::back_inserter(active_contacts_), is_active);
    solver_.prepare(bodies_, active_contacts_,
                    {.restitution = settings_.restitution,
                     .friction = settings_.friction,
                     .time_step = settings_.time_step});
    for (RigidBody& body : bodies_) {
        if (body.is_active()) {
            body.linear_velocity += settings_.gravity * settings_.time_step;
        }
    }
    solver_.solve(bodies_);
    solver_.store_impulses(active_contacts_);
    auto solved = active_contacts_.cbegin();
    for (Contact& contact : contacts_) {
        if (is_active(contact)) {
            contact = *solved++;
        }
    }
}

void World::move_bodies() {
    const float seconds = settings_.time_step;
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        RigidBody& body = bodies_[i];
        body.previous_pose = body.pose;
        if (!body.is_active()) {
            continue;
        }
        const Velocity& correction = solver_.correction(static_cast<BodyId>(i));
        const math::Vec3 linear = body.linear_velocity + correction.linear;
        const math::Vec3 angular = body.angular_velocity + correction.angular;
        body.pose = integrate(body.pose, linear, angular, seconds);
        // No point of the body is faster than this.
        const float speed =
            math::length(linear) + math::length(angular) * bounding_radius(body.shape);
        body.still_seconds = speed < still_speed ? body.still_seconds + seconds : 0.0F;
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
