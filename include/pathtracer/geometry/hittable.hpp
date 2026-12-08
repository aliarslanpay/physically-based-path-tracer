#pragma once

#include "pathtracer/core/interval.hpp"
#include "pathtracer/core/ray.hpp"
#include "pathtracer/geometry/aabb.hpp"
#include "pathtracer/geometry/hit_record.hpp"

namespace pt {

class Hittable {
public:
    virtual ~Hittable() = default;
    // Reports the closest finite t strictly inside ray_t.
    [[nodiscard]] virtual bool hit(const Ray& ray,
                                   const Interval& ray_t,
                                   HitRecord& record) const noexcept = 0;
    // Must enclose every point hit() accepts, including its tolerances.
    [[nodiscard]] virtual Aabb bounding_box() const noexcept = 0;
};

}  // namespace pt
