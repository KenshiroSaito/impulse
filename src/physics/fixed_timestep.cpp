#include "physics/fixed_timestep.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace impulse::physics {

int FixedTimestep::advance(double frame_seconds) {
    assert(frame_seconds >= 0.0);
    const double pending = alpha_ + frame_seconds / static_cast<double>(step_);
    const double whole_steps = std::floor(pending);
    alpha_ = pending - whole_steps;
    slowed_ = whole_steps > max_steps_per_frame;
    return slowed_ ? max_steps_per_frame : static_cast<int>(whole_steps);
}

void FixedTimestep::set_step(float seconds) {
    step_ = std::clamp(seconds, min_step, max_step);
}

} // namespace impulse::physics
