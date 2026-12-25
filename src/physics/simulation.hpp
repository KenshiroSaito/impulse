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
/// Goes back to the bodies and planes at the start and keeps the settings.
struct Reset {};

/// Something that a user does to the simulation.
using Command = std::variant<AddBody, ChangeSettings, Reset>;

struct RecordedCommand {
    std::uint64_t step = 0; // how many steps had run before the command took effect
    Command command;
};

/// A world that is only changed by commands. They are recorded, so that a run can be repeated.
class Simulation {
public:
    explicit Simulation(World initial_world);

    /// The command takes effect at the start of the next step.
    void queue(const Command& command);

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
