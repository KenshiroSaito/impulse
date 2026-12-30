#include "physics/simulation.hpp"

#include <cstddef>
#include <utility>

namespace impulse::physics {

Simulation::Simulation(World initial_world)
    : initial_world_(std::move(initial_world)), world_(initial_world_) {}

void Simulation::queue(const Command& command) {
    pending_.push_back(command);
}

void Simulation::apply_commands() {
    for (const Command& command : pending_) {
        apply(command);
        recording_.push_back({.step = step_count_, .command = command});
    }
    pending_.clear();
}

void Simulation::step() {
    apply_commands();
    world_.step();
    ++step_count_;
}

void Simulation::apply(const Command& command) {
    if (const auto* add = std::get_if<AddBody>(&command)) {
        world_.add_body(add->body);
    } else if (const auto* change = std::get_if<ChangeSettings>(&command)) {
        world_.set_settings(change->settings);
    } else if (const auto* push = std::get_if<Push>(&command)) {
        world_.apply_impulse(push->body, push->impulse, push->point);
    } else if (std::holds_alternative<Clear>(command)) {
        world_.clear_bodies();
    } else {
        const WorldSettings settings = world_.settings();
        world_ = initial_world_;
        world_.set_settings(settings);
    }
}

World replay(const World& initial_world, std::span<const RecordedCommand> recording,
             std::uint64_t step_count) {
    Simulation simulation(initial_world);
    std::size_t next = 0;
    const auto apply_recorded = [&] {
        while (next < recording.size() && recording[next].step == simulation.step_count()) {
            simulation.queue(recording[next].command);
            ++next;
        }
        simulation.apply_commands();
    };
    while (simulation.step_count() < step_count) {
        apply_recorded();
        simulation.step();
    }
    apply_recorded(); // the run may have ended while paused, with commands after the last step
    return simulation.world();
}

} // namespace impulse::physics
