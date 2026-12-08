#include "pathtracer/geometry/aabb.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pt {

Aabb::Aabb(Point3 minimum, Point3 maximum)
    : axes_{Interval{minimum.x(), maximum.x()}, Interval{minimum.y(), maximum.y()},
            Interval{minimum.z(), maximum.z()}} {
    if (!minimum.is_finite() || !maximum.is_finite() || minimum.x() > maximum.x() ||
        minimum.y() > maximum.y() || minimum.z() > maximum.z()) {
        throw std::invalid_argument("AABB requires finite, ordered bounds");
    }
}

bool Aabb::valid() const noexcept {
    return std::isfinite(axes_[0].minimum()) && std::isfinite(axes_[0].maximum()) &&
           std::isfinite(axes_[1].minimum()) && std::isfinite(axes_[1].maximum()) &&
           std::isfinite(axes_[2].minimum()) && std::isfinite(axes_[2].maximum()) &&
           axes_[0].minimum() <= axes_[0].maximum() &&
           axes_[1].minimum() <= axes_[1].maximum() &&
           axes_[2].minimum() <= axes_[2].maximum();
}

Point3 Aabb::minimum() const noexcept {
    return {axes_[0].minimum(), axes_[1].minimum(), axes_[2].minimum()};
}

Point3 Aabb::maximum() const noexcept {
    return {axes_[0].maximum(), axes_[1].maximum(), axes_[2].maximum()};
}

Point3 Aabb::centroid() const noexcept {
    if (!valid()) {
        return {};
    }
    return 0.5 * (minimum() + maximum());
}

Vec3 Aabb::extent() const noexcept {
    return valid() ? maximum() - minimum() : Vec3{};
}

std::size_t Aabb::longest_axis() const noexcept {
    const Vec3 size = extent();
    if (size.x() >= size.y() && size.x() >= size.z()) {
        return 0U;
    }
    return size.y() >= size.z() ? 1U : 2U;
}

double Aabb::surface_area() const noexcept {
    if (!valid()) {
        return 0.0;
    }
    const Vec3 size = extent();
    return 2.0 * (size.x() * size.y() + size.x() * size.z() + size.y() * size.z());
}

bool Aabb::contains(const Point3& point) const noexcept {
    return valid() && point.is_finite() && axes_[0].contains(point.x()) &&
           axes_[1].contains(point.y()) && axes_[2].contains(point.z());
}

bool Aabb::hit(const Ray& ray, Interval ray_t) const noexcept {
    if (!valid() || !ray.origin().is_finite() || !ray.direction().is_finite() ||
        !(ray_t.minimum() <= ray_t.maximum())) {
        return false;
    }
    return hit_slabs(RaySlabs{ray}, ray_t);
}

Aabb::RaySlabs::RaySlabs(const Ray& ray_input) noexcept : ray{ray_input} {
    for (std::size_t axis = 0; axis < 3U; ++axis) {
        const double direction = ray.direction()[axis];
        if (direction != 0.0) {
            const double inverse = 1.0 / direction;
            if (std::isnormal(inverse)) {
                reciprocal[axis] = inverse;
            }
        }
    }
}

bool Aabb::hit_slabs(const RaySlabs& slabs, Interval ray_t) const noexcept {
    constexpr double roundoff = 8.0 * std::numeric_limits<double>::epsilon();
    constexpr double underflow = 2.0 * std::numeric_limits<double>::denorm_min();
    for (std::size_t axis = 0; axis < 3U; ++axis) {
        const double origin = slabs.ray.origin()[axis];
        const double direction = slabs.ray.direction()[axis];
        const double slab_minimum = axes_[axis].minimum();
        const double slab_maximum = axes_[axis].maximum();

        if (direction == 0.0) {
            if (origin < slab_minimum || origin > slab_maximum) {
                return false;
            }
            continue;
        }

        const double low_delta = slab_minimum - origin;
        const double high_delta = slab_maximum - origin;
        // RaySlabs leaves the reciprocal at zero if it overflows or is subnormal.
        const double inverse = slabs.reciprocal[axis];
        double near_t = inverse == 0.0 ? low_delta / direction : low_delta * inverse;
        double far_t = inverse == 0.0 ? high_delta / direction : high_delta * inverse;
        if (near_t > far_t) {
            std::swap(near_t, far_t);
        }
        ray_t = {std::max(ray_t.minimum(), near_t),
                 std::min(ray_t.maximum(), far_t)};
        if (ray_t.maximum() < ray_t.minimum()) {
            // Both limits are off by a few ulps, so a tiny gap can still be a corner hit.
            const double scale = std::max(std::abs(ray_t.minimum()), std::abs(ray_t.maximum()));
            if (ray_t.minimum() - ray_t.maximum() > roundoff * scale + underflow) {
                return false;
            }
        }
    }
    return true;
}

Aabb Aabb::padded(double minimum_extent) const {
    if (!valid() || !std::isfinite(minimum_extent) || minimum_extent < 0.0) {
        throw std::invalid_argument("AABB padding requires a valid box and finite extent");
    }

    Point3 low = minimum();
    Point3 high = maximum();
    for (std::size_t axis = 0; axis < 3U; ++axis) {
        const double size = high[axis] - low[axis];
        if (size < minimum_extent) {
            const double expansion = 0.5 * (minimum_extent - size);
            low[axis] -= expansion;
            high[axis] += expansion;
        }
    }
    return {low, high};
}

const Interval& Aabb::axis_interval(std::size_t axis) const {
    if (axis >= 3U) {
        throw std::out_of_range("AABB axis must be 0, 1, or 2");
    }
    return axes_[axis];
}

Aabb Aabb::surrounding(const Aabb& first, const Aabb& second) {
    if (!first.valid()) {
        return second;
    }
    if (!second.valid()) {
        return first;
    }
    return {{std::min(first.minimum().x(), second.minimum().x()),
             std::min(first.minimum().y(), second.minimum().y()),
             std::min(first.minimum().z(), second.minimum().z())},
            {std::max(first.maximum().x(), second.maximum().x()),
             std::max(first.maximum().y(), second.maximum().y()),
             std::max(first.maximum().z(), second.maximum().z())}};
}

}  // namespace pt
