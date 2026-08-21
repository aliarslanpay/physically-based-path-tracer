#pragma once

#include <cmath>
#include <stdexcept>

#include "pathtracer/core/constants.hpp"
#include "pathtracer/core/random.hpp"
#include "pathtracer/core/vec3.hpp"

namespace pt {

[[nodiscard]] inline Vec3 random_in_unit_sphere(RandomGenerator& rng) noexcept {
    for (;;) {
        const Vec3 candidate{rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0),
                             rng.uniform(-1.0, 1.0)};
        const double length_squared = candidate.length_squared();
        if (length_squared >= constants::direction_epsilon && length_squared < 1.0) {
            return candidate;
        }
    }
}

[[nodiscard]] inline Vec3 random_unit_vector(RandomGenerator& rng) noexcept {
    return random_in_unit_sphere(rng).normalized();
}

class OrthonormalBasis {
public:
    explicit OrthonormalBasis(const Vec3& normal) {
        w_ = normal.normalized();
        if (w_.near_zero()) {
            throw std::invalid_argument("Cannot build a basis from a zero normal");
        }
        const Vec3 helper = std::abs(w_.x()) > 0.9 ? Vec3{0.0, 1.0, 0.0}
                                                    : Vec3{1.0, 0.0, 0.0};
        v_ = cross(w_, helper).normalized();
        u_ = cross(v_, w_);
    }

    [[nodiscard]] Vec3 local(const Vec3& direction) const noexcept {
        return direction.x() * u_ + direction.y() * v_ + direction.z() * w_;
    }

private:
    Vec3 u_{};
    Vec3 v_{};
    Vec3 w_{};
};

[[nodiscard]] inline Vec3 cosine_weighted_hemisphere(RandomGenerator& rng) noexcept {
    const double first = rng.uniform();
    const double second = rng.uniform();
    const double radius = std::sqrt(first);
    const double phi = 2.0 * constants::pi * second;
    return {radius * std::cos(phi), radius * std::sin(phi),
            std::sqrt(std::max(0.0, 1.0 - first))};
}

}  // namespace pt
