#pragma once

#include <cstddef>

#include "pathtracer/core/interval.hpp"
#include "pathtracer/core/ray.hpp"

namespace pt {

class Aabb {
public:
    constexpr Aabb() noexcept = default;
    Aabb(Point3 minimum, Point3 maximum);

    [[nodiscard]] bool valid() const noexcept;
    [[nodiscard]] Point3 minimum() const noexcept;
    [[nodiscard]] Point3 maximum() const noexcept;
    [[nodiscard]] Point3 centroid() const noexcept;
    [[nodiscard]] Vec3 extent() const noexcept;
    [[nodiscard]] std::size_t longest_axis() const noexcept;
    [[nodiscard]] double surface_area() const noexcept;
    [[nodiscard]] bool contains(const Point3& point) const noexcept;
    [[nodiscard]] bool hit(const Ray& ray, Interval ray_t) const noexcept;
    [[nodiscard]] Aabb padded(double minimum_extent) const;

    [[nodiscard]] const Interval& axis_interval(std::size_t axis) const;

    [[nodiscard]] static Aabb surrounding(const Aabb& first, const Aabb& second);

private:
    friend class Bvh;

    struct RaySlabs {
        explicit RaySlabs(const Ray& ray) noexcept;

        const Ray& ray;
        Vec3 reciprocal{};
    };

    [[nodiscard]] bool hit_slabs(const RaySlabs& slabs, Interval ray_t) const noexcept;

    Interval axes_[3]{};
};

}  // namespace pt
