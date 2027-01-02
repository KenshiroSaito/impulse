#include "physics/broad_phase.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>

namespace impulse::physics {

std::span<const BodyPair> BroadPhase::find_pairs(std::span<const RigidBody> bodies) {
    update_boxes(bodies);
    update_neighbours();
    pairs_.clear();
    for (const BodyPair& pair : neighbours_) {
        const RigidBody& a = bodies[pair.a];
        const RigidBody& b = bodies[pair.b];
        if ((a.is_active() || b.is_active()) && math::overlaps(boxes_[pair.a], boxes_[pair.b])) {
            pairs_.push_back(pair);
        }
    }
    return pairs_;
}

void BroadPhase::clear() {
    tree_.clear();
    boxes_.clear();
    neighbours_.clear();
}

void BroadPhase::update_boxes(std::span<const RigidBody> bodies) {
    assert(bodies.size() >= boxes_.size());
    moved_.clear();
    has_moved_.assign(bodies.size(), false);
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const RigidBody& body = bodies[i];
        const bool is_new = i == boxes_.size();
        if (!is_new && !body.is_active()) {
            continue;
        }
        const math::Aabb box = bounding_box(body.shape, body.pose);
        const auto id = static_cast<BodyId>(i);
        if (is_new) {
            boxes_.push_back(box);
            tree_.add(math::expand(box, margin));
        } else {
            boxes_[i] = box;
            if (math::contains(tree_.box(id), box)) {
                continue;
            }
            tree_.move(id, math::expand(box, margin));
        }
        moved_.push_back(id);
        has_moved_[i] = true;
    }
}

void BroadPhase::update_neighbours() {
    if (moved_.empty()) {
        return;
    }
    std::erase_if(neighbours_,
                  [&](const BodyPair& pair) { return has_moved_[pair.a] || has_moved_[pair.b]; });
    const auto kept = static_cast<std::ptrdiff_t>(neighbours_.size());
    for (const BodyId body : moved_) {
        tree_.find_overlaps(tree_.box(body), found_);
        for (const BodyId other : found_) {
            // If both have moved, the pair is found twice.
            if (other != body && (!has_moved_[other] || body < other)) {
                neighbours_.push_back({.a = std::min(body, other), .b = std::max(body, other)});
            }
        }
    }
    const auto first_new = neighbours_.begin() + kept;
    std::ranges::sort(first_new, neighbours_.end());
    std::ranges::inplace_merge(neighbours_, first_new);
}

} // namespace impulse::physics
