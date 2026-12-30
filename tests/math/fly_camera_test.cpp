#include "math/fly_camera.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <numbers>

using namespace impulse::math;
using namespace impulse::test;

namespace {
constexpr float quarter_turn = std::numbers::pi_v<float> / 2;
}

TEST_CASE("FlyCamera looks along -Z and turns right and up", "[math][camera]") {
    FlyCamera camera;
    CHECK(difference(camera.forward(), Vec3{0, 0, -1}) <= 1e-6F);
    CHECK(difference(camera.right(), Vec3{1, 0, 0}) <= 1e-6F);
    camera.turn(quarter_turn, 0.0F);
    CHECK(difference(camera.forward(), Vec3{1, 0, 0}) <= 1e-6F);
    CHECK(difference(camera.right(), Vec3{0, 0, 1}) <= 1e-6F);
    camera.turn(0.0F, 0.5F);
    CHECK(camera.forward().y > 0.0F);
}

TEST_CASE("FlyCamera stops before looking straight up or down", "[math][camera]") {
    for (const float pitch : {100.0F, -100.0F}) {
        FlyCamera camera;
        camera.turn(0.3F, pitch);
        const float limit = std::copysign(FlyCamera::max_pitch, pitch);
        CHECK(difference(camera.forward().y, std::sin(limit)) <= 1e-6F);
        CHECK(difference(length(camera.forward()), 1.0F) <= 1e-6F);
        // The view must still be a proper rotation.
        const Mat4 view = camera.view();
        const Vec3 row{view(0, 0), view(0, 1), view(0, 2)};
        CHECK(difference(row, camera.right()) <= 1e-4F);
    }
}

TEST_CASE("FlyCamera moves relative to its view at a constant speed", "[math][camera]") {
    FlyCamera camera({1, 2, 3}, quarter_turn, 0.0F);
    camera.move({0, 0, 1}, 2.0F);
    CHECK(difference(camera.position(), Vec3{3, 2, 3}) <= 1e-5F);
    camera.move({0, 1, 0}, 1.0F);
    CHECK(difference(camera.position(), Vec3{3, 3, 3}) <= 1e-5F);
    camera.move({}, 5.0F);
    CHECK(difference(camera.position(), Vec3{3, 3, 3}) <= 1e-5F);

    const Vec3 start = camera.position();
    camera.move({1, 0, 1}, 2.0F); // diagonal movement is not faster
    CHECK(difference(length(camera.position() - start), 2.0F) <= 1e-5F);
}

TEST_CASE("FlyCamera finds the direction through a point of the picture", "[math][camera]") {
    const FlyCamera camera({4, -1, 2}, 0.7F, -0.4F);
    const Perspective lens{
        .vertical_fov = 1.0F, .aspect_ratio = 1.6F, .near_distance = 0.1F, .far_distance = 100.0F};
    const Mat4 view_projection = perspective_opengl(lens) * camera.view();
    for (const float x : {-1.0F, 0.0F, 0.3F}) {
        for (const float y : {-0.8F, 0.0F, 1.0F}) {
            const Vec3 direction =
                camera.direction_through(x, y, lens.vertical_fov, lens.aspect_ratio);
            CHECK(difference(length(direction), 1.0F) <= 1e-6F);
            // Drawing a point in that direction must lead back to the same place.
            const Mat4 drawn =
                view_projection * Mat4::translation(camera.position() + direction * 5.0F);
            CHECK(difference(drawn(0, 3) / drawn(3, 3), x) <= 1e-5F);
            CHECK(difference(drawn(1, 3) / drawn(3, 3), y) <= 1e-5F);
        }
    }
}

TEST_CASE("The FlyCamera view puts what is ahead on -Z", "[math][camera]") {
    const FlyCamera camera({4, -1, 2}, 0.7F, -0.4F);
    const Mat4 view = camera.view();
    const Mat4 ahead = view * Mat4::translation(camera.position() + camera.forward() * 3.0F);
    CHECK(difference(Vec3{ahead(0, 3), ahead(1, 3), ahead(2, 3)}, Vec3{0, 0, -3}) <= 1e-5F);
}
