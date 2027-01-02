#include "physics/aabb_tree.hpp"

#include <cassert>
#include <utility>

namespace impulse::physics {

using math::Aabb;

namespace {

/// Half the surface. The chance that a box meets another one grows with it.
float area(const Aabb& box) {
    const math::Vec3 size = box.max - box.min;
    return size.x * size.y + size.y * size.z + size.z * size.x;
}

} // namespace

void AabbTree::add(const Aabb& box) {
    const auto leaf = static_cast<Index>(nodes_.size());
    nodes_.resize(nodes_.size() + 2);
    nodes_[leaf].box = box;
    insert(leaf, leaf + 1);
}

void AabbTree::move(std::uint32_t item, const Aabb& box) {
    const Index leaf = leaf_of(item);
    assert(leaf < nodes_.size());
    const Index inner = remove(leaf);
    nodes_[leaf].box = box;
    insert(leaf, inner);
}

void AabbTree::clear() {
    nodes_.clear();
    root_ = none;
}

const Aabb& AabbTree::box(std::uint32_t item) const {
    assert(leaf_of(item) < nodes_.size());
    return nodes_[leaf_of(item)].box;
}

std::vector<AabbTree::Level> AabbTree::levels() const {
    std::vector<Level> result;
    std::vector<std::pair<Index, int>> open; // nodes to visit and their depths
    if (root_ != none) {
        open.emplace_back(root_, 0);
    }
    while (!open.empty()) {
        const auto [index, depth] = open.back();
        open.pop_back();
        result.push_back({.box = nodes_[index].box, .depth = depth});
        if (!is_leaf(index)) {
            for (const Index child : nodes_[index].children) {
                open.emplace_back(child, depth + 1);
            }
        }
    }
    return result;
}

void AabbTree::find_overlaps(const Aabb& box, std::vector<std::uint32_t>& items) {
    items.clear();
    stack_.clear();
    if (root_ != none) {
        stack_.push_back(root_);
    }
    while (!stack_.empty()) {
        const Index index = stack_.back();
        stack_.pop_back();
        const Node& node = nodes_[index];
        if (!math::overlaps(node.box, box)) {
            continue;
        }
        if (is_leaf(index)) {
            items.push_back(index / 2);
        } else {
            stack_.insert(stack_.end(), node.children.begin(), node.children.end());
        }
    }
}

void AabbTree::insert(Index leaf, Index inner) {
    if (root_ == none) {
        root_ = leaf;
        return;
    }
    const Index sibling = find_sibling(nodes_[leaf].box);
    const Index parent = nodes_[sibling].parent;
    replace_child(parent, sibling, inner);
    nodes_[inner].children = {sibling, leaf};
    nodes_[sibling].parent = inner;
    nodes_[leaf].parent = inner;
    refit(inner);
}

AabbTree::Index AabbTree::remove(Index leaf) {
    const Index inner = nodes_[leaf].parent;
    if (inner == none) { // the only box
        root_ = none;
        return none;
    }
    const auto& children = nodes_[inner].children;
    const Index sibling = children[0] == leaf ? children[1] : children[0];
    const Index parent = nodes_[inner].parent;
    replace_child(parent, inner, sibling);
    refit(parent);
    return inner;
}

AabbTree::Index AabbTree::find_sibling(const Aabb& box) const {
    Index best = root_;
    while (!is_leaf(best)) {
        const Node& node = nodes_[best];
        const float merged = area(math::merge(node.box, box));
        // All nodes above the new leaf grow. Going down from here adds the growth of this node.
        const float growth = merged - area(node.box);
        const auto cost = [&](Index child) {
            const Aabb& child_box = nodes_[child].box;
            const float merged_child = area(math::merge(child_box, box));
            return growth + (is_leaf(child) ? merged_child : merged_child - area(child_box));
        };
        const float first = cost(node.children[0]);
        const float second = cost(node.children[1]);
        if (merged < first && merged < second) {
            break;
        }
        best = second < first ? node.children[1] : node.children[0];
    }
    return best;
}

void AabbTree::replace_child(Index parent, Index child, Index replacement) {
    nodes_[replacement].parent = parent;
    if (parent == none) {
        root_ = replacement;
    } else {
        auto& children = nodes_[parent].children;
        children[children[0] == child ? 0 : 1] = replacement;
    }
}

void AabbTree::refit(Index node) {
    for (; node != none; node = nodes_[node].parent) {
        const auto& children = nodes_[node].children;
        nodes_[node].box = math::merge(nodes_[children[0]].box, nodes_[children[1]].box);
        rotate(node);
    }
}

void AabbTree::rotate(Index node) {
    // Swapping a child with a child of its sibling changes only the box of the sibling.
    struct Swap {
        Index child = none;
        Index sibling = none;
        Index grandchild = none;
        Aabb box;
    } best;
    float best_gain = 0.0F;
    const auto [first, second] = nodes_[node].children;
    for (const auto& [child, sibling] : {std::pair{first, second}, std::pair{second, first}}) {
        if (is_leaf(sibling)) {
            continue;
        }
        const auto [left, right] = nodes_[sibling].children;
        for (const auto& [grandchild, stays] : {std::pair{left, right}, std::pair{right, left}}) {
            const Aabb box = math::merge(nodes_[stays].box, nodes_[child].box);
            const float gain = area(nodes_[sibling].box) - area(box);
            if (gain > best_gain) {
                best = {.child = child, .sibling = sibling, .grandchild = grandchild, .box = box};
                best_gain = gain;
            }
        }
    }
    if (best.child != none) {
        replace_child(node, best.child, best.grandchild);
        replace_child(best.sibling, best.grandchild, best.child);
        nodes_[best.sibling].box = best.box;
    }
}

} // namespace impulse::physics
