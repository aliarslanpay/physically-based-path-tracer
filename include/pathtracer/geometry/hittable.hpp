#pragma once

#include "pathtracer/core/interval.hpp"
#include "pathtracer/core/ray.hpp"
#include "pathtracer/geometry/hit_record.hpp"

namespace pt {

class Hittable {
public:
    virtual ~Hittable() = default;
    [[nodiscard]] virtual bool hit(const Ray& ray,
                                   const Interval& ray_t,
                                   HitRecord& record) const noexcept = 0;
};

}  // namespace pt
