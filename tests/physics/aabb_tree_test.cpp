#include "../math/math_test_support.hpp"
#include "physics/aabb_tree.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

using namespace impulse::physics;
using impulse::math::Aabb;
using impulse::math::Vec3;
using impulse::test::Random;

namespace {

Aabb random_box(Random& random) {
    const Vec3 center = random.vector(5.0F);
    const Vec3 half{random.number(0.05F, 1.0F), random.number(0.05F, 1.0F),
                    random.number(0.05F, 1.0F)};
    return {.min = center - half, .max = center + half};
}

/// Compares the tree with a search through all boxes.
void check_overlaps(AabbTree& tree, const std::vector<Aabb>& boxes, const Aabb& box) {
    std::vector<std::uint32_t> expected;
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        if (overlaps(boxes[i], box)) {
            expected.push_back(static_cast<std::uint32_t>(i));
        }
    }
    std::vector<std::uint32_t> found;
    tree.find_overlaps(box, found);
    std::ranges::sort(found);
    REQUIRE(found == expected);
}

} // namespace

TEST_CASE("An empty tree finds nothing", "[aabb_tree]") {
    AabbTree tree;
    check_overlaps(tree, {}, {.min = {-1, -1, -1}, .max = {1, 1, 1}});
    CHECK(tree.levels().empty());
}

TEST_CASE("The only box of a tree can move", "[aabb_tree]") {
    AabbTree tree;
    const Aabb here{.min = {0, 0, 0}, .max = {1, 1, 1}};
    const Aabb there{.min = {5, 0, 0}, .max = {6, 1, 1}};
    tree.add(here);
    check_overlaps(tree, {here}, here);
    tree.move(0, there);
    CHECK(tree.box(0) == there);
    check_overlaps(tree, {there}, here);
    check_overlaps(tree, {there}, there);
    tree.add(here);
    check_overlaps(tree, {there, here}, here);
}

TEST_CASE("The tree finds the same boxes as a full search", "[aabb_tree]") {
    Random random(1);
    AabbTree tree;
    for (int round = 0; round < 2; ++round) {
        std::vector<Aabb> boxes;
        for (int i = 0; i < 1500; ++i) {
            boxes.push_back(random_box(random));
            tree.add(boxes.back());
            const auto item = static_cast<std::uint32_t>(random.number(0.0F, 1.0F) *
                                                         static_cast<float>(boxes.size()));
            boxes[item] = random_box(random);
            tree.move(item, boxes[item]);
            check_overlaps(tree, boxes, random_box(random));
        }
        tree.clear(); // and the second round starts again
    }
}

TEST_CASE("Boxes in a row do not make the tree deep", "[aabb_tree]") {
    // Without rotations every box would go below the last one.
    AabbTree tree;
    for (int i = 0; i < 1024; ++i) {
        const Vec3 corner{static_cast<float>(i) * 1.5F, 0.0F, 0.0F};
        tree.add({.min = corner, .max = corner + Vec3{1, 1, 1}});
    }
    const int deepest = std::ranges::max(tree.levels(), {}, &AabbTree::Level::depth).depth;
    CHECK(deepest >= 10); // no binary tree with 1024 leaves has fewer levels
    CHECK(deepest <= 20);
}

TEST_CASE("The levels of a tree enclose each other", "[aabb_tree]") {
    Random random(2);
    AabbTree tree;
    std::vector<Aabb> boxes(100);
    std::ranges::generate(boxes, [&] { return random_box(random); });
    for (const Aabb& box : boxes) {
        tree.add(box);
    }
    const std::vector<AabbTree::Level> levels = tree.levels();
    REQUIRE(levels.size() == 199); // 100 leaves and 99 inner nodes
    CHECK(levels.front().depth == 0);
    std::vector<Aabb> enclosing; // from the root to the current node
    for (const AabbTree::Level& level : levels) {
        const auto depth = static_cast<std::size_t>(level.depth);
        REQUIRE(depth <= enclosing.size());
        enclosing.resize(depth);
        if (!enclosing.empty()) {
            REQUIRE(contains(enclosing.back(), level.box));
        }
        enclosing.push_back(level.box);
    }
    for (const Aabb& box : boxes) {
        CHECK(std::ranges::count(levels, box, &AabbTree::Level::box) == 1);
    }
}
