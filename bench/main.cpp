#include "physics/rolling_stats.hpp"
#include "physics/spawn.hpp"
#include "physics/step_times.hpp"
#include "physics/world.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <random>
#include <span>
#include <string_view>

namespace impulse::bench {
namespace {

using physics::RollingStats;
using physics::ShowerKind;
using physics::StepTimes;
using physics::World;

struct Scenario {
    const char* name;
    ShowerKind kind;
    int count;
    float pit_half_width;
};

constexpr std::array scenarios{
    Scenario{.name = "1,000 spheres",
             .kind = ShowerKind::spheres,
             .count = 1000,
             .pit_half_width = 3.0F},
    Scenario{.name = "5,000 spheres",
             .kind = ShowerKind::spheres,
             .count = 5000,
             .pit_half_width = 6.0F},
    Scenario{
        .name = "1,000 boxes", .kind = ShowerKind::boxes, .count = 1000, .pit_half_width = 3.0F},
};

/// A shower of bodies above a pit, always the same.
World make_world(const Scenario& scenario) {
    World world;
    physics::WorldSettings settings;
    settings.sleeping = false; // sleeping bodies cost nothing, so there would be nothing to measure
    world.set_settings(settings);
    physics::add_pit(world, scenario.pit_half_width);
    std::mt19937 engine; // NOLINT(bugprone-random-generator-seed): every run must be the same
    for (const physics::BodyDef& body :
         physics::shower(scenario.kind, scenario.count, scenario.pit_half_width, 1.0F, engine)) {
        world.add_body(body);
    }
    return world;
}

/// Prints the times of the last steps as a row of a table, and returns the hash of the final state.
std::uint64_t run(const Scenario& scenario, int steps) {
    World world = make_world(scenario);
    RollingStats total;
    RollingStats broad_phase;
    RollingStats narrow_phase;
    RollingStats solver;
    RollingStats integration;
    for (int i = 0; i < steps; ++i) {
        world.step();
        const StepTimes& times = world.step_times();
        total.add(times.total());
        broad_phase.add(times.broad_phase);
        narrow_phase.add(times.narrow_phase);
        solver.add(times.solver);
        integration.add(times.integration);
    }
    const auto print = [](float milliseconds) {
        std::printf(" %.2f |", static_cast<double>(milliseconds));
    };
    std::printf("| %s | %zu |", scenario.name, world.contacts().size());
    print(total.mean());
    print(total.max());
    print(broad_phase.mean());
    print(narrow_phase.mean());
    print(solver.mean());
    print(integration.mean());
    std::printf("\n");
    return physics::state_hash(world);
}

int run_all(std::span<char*> arguments) {
    const bool quick = arguments.size() == 2 && std::string_view(arguments[1]) == "--quick";
    if (arguments.size() > 1 && !quick) {
        std::fprintf(stderr, "Usage: impulse_bench [--quick]\n");
        return EXIT_FAILURE;
    }
#ifndef NDEBUG
    std::printf("This is a debug build. Measure with the release preset.\n\n");
#endif
    // After ten seconds the bodies have piled up. The table shows the last two seconds.
    const int steps = quick ? 2 : 600;
    std::printf("Milliseconds per step, mean of the last %zu of %d steps\n\n",
                RollingStats::capacity, steps);
    std::printf("| Scenario | Contact points | Step | Slowest step | Broad phase | Narrow phase | "
                "Solver | Integration |\n|---|---|---|---|---|---|---|---|\n");
    std::array<std::uint64_t, scenarios.size()> hashes{};
    for (std::size_t i = 0; i < scenarios.size(); ++i) {
        hashes.at(i) = run(scenarios.at(i), steps);
    }
    std::printf("\nHashes of the final states:");
    for (const std::uint64_t hash : hashes) {
        std::printf(" %016llx", static_cast<unsigned long long>(hash));
    }
    std::printf("\n");
    return EXIT_SUCCESS;
}

} // namespace
} // namespace impulse::bench

int main(int argc, char** argv) {
    try {
        return impulse::bench::run_all({argv, static_cast<std::size_t>(argc)});
    } catch (const std::exception& error) {
        std::fprintf(stderr, "impulse_bench stopped: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
