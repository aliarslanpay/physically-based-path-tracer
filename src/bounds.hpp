#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "pathtracer/core/constants.hpp"
#include "pathtracer/geometry/aabb.hpp"

namespace pt::detail {

// Moves each face out by one ulp to undo any inward rounding of the bounds.
[[nodiscard]] inline Aabb round_outward(Point3 low, Point3 high) {
    constexpr double infinity = std::numeric_limits<double>::infinity();
    for (std::size_t axis = 0; axis < 3U; ++axis) {
        low[axis] = std::nextafter(low[axis], -infinity);
        high[axis] = std::nextafter(high[axis], infinity);
    }
    return {low, high};
}

[[nodiscard]] inline Aabb pad_triangle_bounds(const Aabb& bounds) {
    // Up to two barycentric weights can be as low as -epsilon, which puts a hit
    // at most 2 * epsilon * extent outside the vertices.
    constexpr double margin = 2.0 * constants::triangle_barycentric_epsilon +
                              8.0 * std::numeric_limits<double>::epsilon();
    const Vec3 padding = margin * bounds.extent();
    const Aabb padded = Aabb{bounds.minimum() - padding, bounds.maximum() + padding}.padded(
        constants::minimum_bounding_box_extent);
    return round_outward(padded.minimum(), padded.maximum());
}

[[nodiscard]] inline Aabb triangle_bounds(const Point3& first,
                                          const Point3& second,
                                          const Point3& third) {
    const Point3 low{std::min({first.x(), second.x(), third.x()}),
                     std::min({first.y(), second.y(), third.y()}),
                     std::min({first.z(), second.z(), third.z()})};
    const Point3 high{std::max({first.x(), second.x(), third.x()}),
                      std::max({first.y(), second.y(), third.y()}),
                      std::max({first.z(), second.z(), third.z()})};
    return pad_triangle_bounds({low, high});
}

}  // namespace pt::detail
