#pragma once

#include <memory>

#include "pathtracer/geometry/hittable.hpp"

namespace pt {

class Material;

class Sphere final : public Hittable {
public:
    Sphere(Point3 center, double radius, std::shared_ptr<const Material> material);

    [[nodiscard]] bool hit(const Ray& ray,
                           const Interval& ray_t,
                           HitRecord& record) const noexcept override;

private:
    Point3 center_;
    double radius_;
    std::shared_ptr<const Material> material_;
};

}  // namespace pt
