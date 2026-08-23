#pragma once

#include <memory>

#include "pathtracer/geometry/hittable.hpp"

namespace pt {

class Material;

class Triangle final : public Hittable {
public:
    Triangle(Point3 first,
             Point3 second,
             Point3 third,
             std::shared_ptr<const Material> material);

    [[nodiscard]] bool hit(const Ray& ray,
                           const Interval& ray_t,
                           HitRecord& record) const noexcept override;
    [[nodiscard]] Aabb bounding_box() const noexcept override { return bounding_box_; }

private:
    Point3 first_;
    Vec3 edge_one_;
    Vec3 edge_two_;
    Vec3 outward_normal_;
    std::shared_ptr<const Material> material_;
    Aabb bounding_box_;
};

}  // namespace pt
