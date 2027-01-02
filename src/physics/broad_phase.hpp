#pragma once

#include "math/aabb.hpp"
#include "physics/aabb_tree.hpp"
#include "physics/contact_solver.hpp"
#include "physics/rigid_body.hpp"

#include <compare>
#include <span>
#include <vector>

namespace impulse::physics {

struct BodyPair {
    BodyId a; // smaller than b
    BodyId b;

    constexpr auto operator<=>(const BodyPair&) const = default;
};

/// Finds the pairs of bodies that may touch, without comparing every body with every other one.
///
/// A tree holds a box around each body that is a little larger than needed. As long as the body
/// stays inside it, the tree does not change, and neither does the list of overlapping boxes. The
/// pairs that are found depend only on the bodies and not on the shape of the tree.
class BroadPhase {
public:
    /// How far the boxes in the tree reach beyond the bodies. In metres.
    static constexpr float margin = 0.05F;

    /// Finds the pairs whose bounding boxes overlap, in the order of their IDs. At least one body
    /// of each pair is active. Since the last call, bodies may have been added at the end, and
    /// active ones may have moved.
    std::span<const BodyPair> find_pairs(std::span<const RigidBody> bodies);

    /// Must be called when the bodies are removed.
    void clear();

    /// The boxes are where they were when the pairs were last looked for.
    [[nodiscard]] const AabbTree& tree() const { return tree_; }

private:
    /// Lets the boxes follow the bodies, and lists the bodies that have left their box in the tree.
    void update_boxes(std::span<const RigidBody> bodies);
    /// Replaces the neighbours of the bodies that have left their box.
    void update_neighbours();

    AabbTree tree_;
    std::vector<math::Aabb> boxes_;    // exactly around the bodies
    std::vector<BodyPair> neighbours_; // whose boxes in the tree overlap, in order
    std::vector<BodyPair> pairs_;      // the result
    std::vector<BodyId> moved_;        // have a new box in the tree
    std::vector<bool> has_moved_;      // for each body, whether it is in moved_
    std::vector<BodyId> found_;        // near one of these bodies
};

} // namespace impulse::physics
