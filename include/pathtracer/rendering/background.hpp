#pragma once

#include "pathtracer/core/ray.hpp"

namespace pt {

class Background {
public:
    [[nodiscard]] static constexpr Background solid(Color color) noexcept {
        return {color, color};
    }

    [[nodiscard]] static constexpr Background vertical_gradient(Color bottom,
                                                                Color top) noexcept {
        return {bottom, top};
    }

    [[nodiscard]] Color sample(const Ray& ray) const noexcept {
        const Vec3 direction = ray.direction().normalized();
        if (direction.near_zero()) {
            return bottom_;
        }
        const double blend = 0.5 * (direction.y() + 1.0);
        return (1.0 - blend) * bottom_ + blend * top_;
    }

private:
    constexpr Background(Color bottom, Color top) noexcept : bottom_{bottom}, top_{top} {}

    Color bottom_{};
    Color top_{};
};

}  // namespace pt
