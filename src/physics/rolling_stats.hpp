#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <numeric>

namespace impulse::physics {

/// The mean and the maximum of the last 120 values.
class RollingStats {
public:
    static constexpr std::size_t capacity = 120;

    void add(float value) {
        values_[next_] = value;
        next_ = (next_ + 1) % capacity;
        count_ = std::min(count_ + 1, capacity);
    }

    /// 0 when there are no values.
    [[nodiscard]] float mean() const {
        const float sum = std::accumulate(values_.begin(), values_.end(), 0.0F);
        return count_ == 0 ? 0.0F : sum / static_cast<float>(count_);
    }

    /// 0 when there are no values. The values must not be negative.
    [[nodiscard]] float max() const { return *std::ranges::max_element(values_); }

private:
    std::array<float, capacity> values_{}; // 0 where there is no value yet
    std::size_t next_ = 0;
    std::size_t count_ = 0;
};

} // namespace impulse::physics
