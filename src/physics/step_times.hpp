#pragma once

#include <chrono>

namespace impulse::physics {

/// How long the phases of a step took, in milliseconds.
struct StepTimes {
    float broad_phase = 0.0F;  // finding the pairs of bodies that are close to each other
    float narrow_phase = 0.0F; // finding the contacts of these pairs and of the planes
    float solver = 0.0F;       // including islands and sleeping
    float integration = 0.0F;  // moving the bodies

    [[nodiscard]] float total() const { return broad_phase + narrow_phase + solver + integration; }
};

/// Writes the milliseconds from its construction to its destruction to `result`.
class ScopedTimer {
public:
    explicit ScopedTimer(float& result) : result_(result) {}
    ~ScopedTimer() {
        result_ = std::chrono::duration<float, std::milli>(Clock::now() - start_).count();
    }
    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;
    ScopedTimer(ScopedTimer&&) = delete;
    ScopedTimer& operator=(ScopedTimer&&) = delete;

private:
    using Clock = std::chrono::steady_clock;

    float& result_;
    Clock::time_point start_ = Clock::now();
};

} // namespace impulse::physics
