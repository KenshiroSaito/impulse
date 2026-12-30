#pragma once

#include "physics/rigid_body.hpp"
#include "physics/world.hpp"

#include <cstdint>
#include <span>
#include <variant>
#include <vector>

namespace impulse::physics {

struct AddBody {
    BodyDef body;
};
struct ChangeSettings {
    WorldSettings settings;
};
/// Applies an impulse at a point in world space.
struct Push {
    BodyId body = 0;
    math::Vec3 impulse; // N s
    math::Vec3 point;
};
/// Removes all bodies and keeps the planes and settings.
struct Clear {};
/// Goes back to the bodies and planes at the start and keeps the settings.
struct Reset {};

/// Something that a user does to the simulation.
using Command = std::variant<AddBody, ChangeSettings, Push, Clear, Reset>;

struct RecordedCommand {
    std::uint64_t step = 0; // how many steps had run before the command took effect
    Command command;
};

/// A world that is only changed by commands. They are recorded, so that a run can be repeated.
class Simulation {
public:
    explicit Simulation(World initial_world);

    /// The command takes effect in the next step() or apply_commands().
    void queue(const Command& command);

    /// Applies the queued commands without letting time pass, so that a paused simulation shows
    /// them. Whether this is called or not makes no difference to the steps that follow.
    void apply_commands();

    void step();

    [[nodiscard]] const World& world() const { return world_; }
    [[nodiscard]] std::uint64_t step_count() const { return step_count_; }
    [[nodiscard]] std::span<const RecordedCommand> recording() const { return recording_; }

private:
    void apply(const Command& command);

    World initial_world_;
    World world_;
    std::uint64_t step_count_ = 0;
    std::vector<Command> pending_;
    std::vector<RecordedCommand> recording_;
};

/// Repeats a recorded run from its initial world and returns the world after `step_count` steps.
World replay(const World& initial_world, std::span<const RecordedCommand> recording,
             std::uint64_t step_count);

} // namespace impulse::physics
