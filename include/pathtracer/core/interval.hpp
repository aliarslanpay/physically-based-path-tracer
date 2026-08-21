#pragma once

#include <algorithm>
#include <limits>

namespace pt {

class Interval {
public:
    constexpr Interval() noexcept
        : minimum_{std::numeric_limits<double>::infinity()},
          maximum_{-std::numeric_limits<double>::infinity()} {}
    constexpr Interval(double minimum, double maximum) noexcept
        : minimum_{minimum}, maximum_{maximum} {}

    [[nodiscard]] constexpr double minimum() const noexcept { return minimum_; }
    [[nodiscard]] constexpr double maximum() const noexcept { return maximum_; }
    [[nodiscard]] constexpr bool contains(double value) const noexcept {
        return minimum_ <= value && value <= maximum_;
    }
    [[nodiscard]] constexpr bool surrounds(double value) const noexcept {
        return minimum_ < value && value < maximum_;
    }
    [[nodiscard]] constexpr double clamp(double value) const noexcept {
        return std::clamp(value, minimum_, maximum_);
    }

    [[nodiscard]] static constexpr Interval universe() noexcept {
        return {-std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity()};
    }

private:
    double minimum_;
    double maximum_;
};

}  // namespace pt
