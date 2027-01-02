#pragma once

#include "math/aabb.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace impulse::physics {

/// Finds the boxes that overlap a given box without looking at all of them. The boxes are the
/// leaves of a binary tree, in which every node encloses its two children.
///
/// Boxes are numbered in the order in which they are added. They can move, but single boxes cannot
/// be removed.
class AabbTree {
public:
    void add(const math::Aabb& box);
    void move(std::uint32_t item, const math::Aabb& box);
    void clear();

    [[nodiscard]] const math::Aabb& box(std::uint32_t item) const;

    /// A node of the tree and the number of nodes above it.
    struct Level {
        math::Aabb box;
        int depth = 0;
    };

    /// All nodes, each one before those that it encloses. For tests and debug drawing.
    [[nodiscard]] std::vector<Level> levels() const;

    /// Writes the numbers of the boxes that overlap `box` to `items`, in no particular order.
    void find_overlaps(const math::Aabb& box, std::vector<std::uint32_t>& items);

private:
    // Each box brings two nodes along: its leaf, which has an even index, and an inner node after
    // it. A tree with n leaves has n - 1 inner nodes, so the one of the first box stays unused.
    using Index = std::uint32_t;
    static constexpr Index none = 0xffffffffU;

    struct Node {
        math::Aabb box;
        Index parent = none;
        std::array<Index, 2> children{none, none};
    };

    static Index leaf_of(std::uint32_t item) { return 2 * item; }
    static bool is_leaf(Index node) { return node % 2 == 0; }

    /// Puts a leaf into the tree. `inner` is an unused node that becomes its parent.
    void insert(Index leaf, Index inner);
    /// Takes a leaf out and returns the inner node that this leaves unused.
    Index remove(Index leaf);
    /// The node next to which a new box makes the tree grow the least.
    [[nodiscard]] Index find_sibling(const math::Aabb& box) const;
    void replace_child(Index parent, Index child, Index replacement);
    /// Updates a node and all nodes above it after a change below.
    void refit(Index node);
    /// Swaps a child with a grandchild from the other side if that makes the tree tighter.
    void rotate(Index node);

    std::vector<Node> nodes_;
    Index root_ = none;
    std::vector<Index> stack_; // used by find_overlaps
};

} // namespace impulse::physics
