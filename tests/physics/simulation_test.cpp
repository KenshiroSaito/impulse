#include "physics/simulation.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace impulse::physics;
using impulse::test::run;
using impulse::test::sphere_pit;

namespace {

BodyDef sphere_above_pit(float height) {
    return {.shape = Sphere{.radius = 0.3F},
            .mass = 100.0F,
            .pose = {.position = {0.1F, height, -0.2F}, .orientation = {}}};
}

} // namespace

TEST_CASE("The same scenario gives exactly the same state twice", "[determinism]") {
    World first = sphere_pit(64, 1);
    World second = sphere_pit(64, 1);
    for (int i = 0; i < 600; ++i) {
        first.step();
        second.step();
        REQUIRE(state_hash(first) == state_hash(second));
    }
}

TEST_CASE("A copied world continues like the original", "[determinism]") {
    World original = sphere_pit(64, 2);
    run(original, 100);
    World copy = original;
    run(original, 200);
    run(copy, 200);
    CHECK(state_hash(original) == state_hash(copy));
}

TEST_CASE("The state hash notices the smallest change of any value", "[determinism]") {
    const auto hash = [](const BodyDef& def) {
        World world;
        world.add_body(def);
        return state_hash(world);
    };
    const BodyDef original = sphere_above_pit(1.0F);
    BodyDef changed = original;
    CHECK(hash(changed) == hash(original));
    for (float* value :
         {&changed.pose.position.x, &changed.pose.position.y, &changed.pose.position.z,
          &changed.pose.orientation.x, &changed.pose.orientation.y, &changed.pose.orientation.z,
          &changed.pose.orientation.w, &changed.linear_velocity.x, &changed.linear_velocity.y,
          &changed.linear_velocity.z, &changed.angular_velocity.x, &changed.angular_velocity.y,
          &changed.angular_velocity.z}) {
        const float before = *value;
        *value = std::nextafter(before, 100.0F);
        CHECK(hash(changed) != hash(original));
        *value = before;
    }
}

TEST_CASE("Replaying recorded commands gives exactly the same state", "[determinism]") {
    const World initial = sphere_pit(32, 3);
    Simulation simulation(initial);
    const auto run_steps = [&](int steps) {
        for (int i = 0; i < steps; ++i) {
            simulation.step();
        }
    };
    run_steps(50);
    simulation.queue(AddBody{sphere_above_pit(4.0F)});
    simulation.queue(AddBody{sphere_above_pit(5.0F)});
    run_steps(20);
    simulation.queue(Push{.body = 3, .impulse = {50.0F, 100.0F, 0.0F}, .point = {}});
    run_steps(20);
    simulation.queue(ChangeSettings{{.gravity = {1.0F, -5.0F, 0.0F},
                                     .restitution = 0.8F,
                                     .friction = 0.2F,
                                     .time_step = 1.0F / 120.0F}});
    run_steps(70);
    simulation.queue(Reset{});
    simulation.queue(AddBody{sphere_above_pit(6.0F)});
    run_steps(100);
    simulation.queue(Clear{});
    simulation.queue(AddBody{sphere_above_pit(1.0F)});
    run_steps(50);

    REQUIRE(simulation.recording().size() == 8);
    const World replayed = replay(initial, simulation.recording(), simulation.step_count());
    CHECK(state_hash(replayed) == state_hash(simulation.world()));

    // Without the commands the result is a different one.
    const World without = replay(initial, {}, simulation.step_count());
    CHECK(state_hash(without) != state_hash(simulation.world()));
}

TEST_CASE("A command takes effect at the start of the next step", "[simulation]") {
    Simulation simulation{World{}};
    simulation.step();
    simulation.queue(AddBody{sphere_above_pit(1.0F)});
    CHECK(simulation.world().bodies().empty());
    CHECK(simulation.recording().empty());
    simulation.step();
    CHECK(simulation.world().bodies().size() == 1);
    CHECK(simulation.world().bodies()[0].linear_velocity.y < 0.0F);
    REQUIRE(simulation.recording().size() == 1);
    CHECK(simulation.recording()[0].step == 1);
}

TEST_CASE("Applying commands while paused does not change the run", "[determinism]") {
    const World initial = sphere_pit(16, 5);
    Simulation paused(initial);
    Simulation unpaused(initial);
    for (Simulation* simulation : {&paused, &unpaused}) {
        for (int i = 0; i < 30; ++i) {
            simulation->step();
        }
        simulation->queue(AddBody{sphere_above_pit(4.0F)});
    }
    paused.apply_commands();
    CHECK(paused.step_count() == 30);
    CHECK(paused.world().bodies().size() == 17);
    CHECK(unpaused.world().bodies().size() == 16);

    // A run that ends while paused can be replayed too.
    CHECK(state_hash(replay(initial, paused.recording(), 30)) == state_hash(paused.world()));

    paused.step();
    unpaused.step();
    CHECK(state_hash(paused.world()) == state_hash(unpaused.world()));
}

TEST_CASE("Clear removes the bodies and keeps the planes and settings", "[simulation]") {
    Simulation simulation{sphere_pit(4, 4)};
    for (int i = 0; i < 60; ++i) {
        simulation.step();
    }
    REQUIRE_FALSE(simulation.world().contacts().empty());
    WorldSettings weightless;
    weightless.gravity = {};
    simulation.queue(ChangeSettings{weightless});
    simulation.queue(Clear{});
    simulation.apply_commands();
    CHECK(simulation.world().bodies().empty());
    CHECK(simulation.world().contacts().empty());
    CHECK(simulation.world().islands().empty());
    CHECK(simulation.world().planes().size() == 5);
    CHECK(simulation.world().settings().gravity == impulse::math::Vec3{});
}

TEST_CASE("Reset restores the bodies and keeps the settings", "[simulation]") {
    Simulation simulation{sphere_pit(4, 4)};
    WorldSettings weightless;
    weightless.gravity = {};
    simulation.queue(ChangeSettings{weightless});
    simulation.queue(AddBody{sphere_above_pit(3.0F)});
    simulation.step();
    CHECK(simulation.world().bodies().size() == 5);
    simulation.queue(Reset{});
    simulation.step();
    CHECK(simulation.world().bodies().size() == 4);
    CHECK(simulation.world().settings().gravity == impulse::math::Vec3{});
}
