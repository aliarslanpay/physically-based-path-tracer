#pragma once

#include "pathtracer/core/constants.hpp"
#include "pathtracer/core/vec3.hpp"

namespace pt {

class Ray {
public:
    constexpr Ray() noexcept = default;
    constexpr Ray(Point3 origin, Vec3 direction) noexcept
        : origin_{origin}, direction_{direction} {}

    [[nodiscard]] constexpr const Point3& origin() const noexcept { return origin_; }
    [[nodiscard]] constexpr const Vec3& direction() const noexcept { return direction_; }
    [[nodiscard]] constexpr Point3 at(double parameter) const noexcept {
        return origin_ + parameter * direction_;
    }

private:
    Point3 origin_{};
    Vec3 direction_{};
};

[[nodiscard]] inline Ray spawn_ray(const Point3& point,
                                   const Vec3& surface_normal,
                                   const Vec3& direction) noexcept {
    const double side = dot(direction, surface_normal) >= 0.0 ? 1.0 : -1.0;
    return {point + side * constants::ray_origin_offset * surface_normal, direction};
}

}  // namespace pt
