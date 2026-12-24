#pragma once

namespace impulse::physics {

/// Turns the variable time between rendered frames into a whole number of equal simulation steps.
class FixedTimestep {
public:
    static constexpr float min_step = 1.0F / 240.0F;
    static constexpr float max_step = 1.0F / 30.0F;
    static constexpr float default_step = 1.0F / 60.0F;
    static constexpr int max_steps_per_frame = 8;

    /// Adds the duration of a frame and returns how many steps to run now, at most
    /// max_steps_per_frame. Whole steps beyond that are dropped, so that a slow frame cannot cause
    /// an even slower one.
    int advance(double frame_seconds);

    /// How far the present lies between the previous state (0) and the current state (1).
    [[nodiscard]] float alpha() const { return static_cast<float>(alpha_); }

    /// Whether the last advance() dropped time.
    [[nodiscard]] bool slowed() const { return slowed_; }

    /// The duration of one step in seconds.
    [[nodiscard]] float step() const { return step_; }

    /// Clamps to the range from min_step to max_step. Keeps alpha, so nothing jumps on screen.
    void set_step(float seconds);

private:
    float step_ = default_step;
    double alpha_ = 0.0; // the accumulator divided by the step
    bool slowed_ = false;
};

} // namespace impulse::physics
