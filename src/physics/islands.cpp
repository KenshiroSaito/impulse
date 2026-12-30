#include "physics/islands.hpp"

#include <algorithm>
#include <cstddef>
#include <numeric>

namespace impulse::physics {

void find_islands(std::span<const RigidBody> bodies, std::span<const Contact> contacts,
                  std::vector<BodyId>& islands) {
    // Union-find: each body refers to one with a smaller ID in the same island, or to itself.
    islands.resize(bodies.size());
    std::iota(islands.begin(), islands.end(), BodyId{0});
    const auto root = [&](BodyId body) {
        while (islands[body] != body) {
            islands[body] = islands[islands[body]]; // shortens the way for the next search
            body = islands[body];
        }
        return body;
    };
    for (const Contact& contact : contacts) {
        if (contact.body_b == no_body || bodies[contact.body_a].is_static() ||
            bodies[contact.body_b].is_static()) {
            continue;
        }
        const BodyId a = root(contact.body_a);
        const BodyId b = root(contact.body_b);
        islands[std::max(a, b)] = std::min(a, b);
    }
    for (BodyId& island : islands) {
        island = islands[island]; // smaller IDs come first, so this is already the root
    }
}

} // namespace impulse::physics
