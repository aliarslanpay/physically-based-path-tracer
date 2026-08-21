#pragma once

#include "pathtracer/core/ray.hpp"

namespace pt {

class Material;

struct HitRecord {
    Point3 point{};
    Vec3 normal{};
    double t{0.0};
    bool front_face{false};
    const Material* material{nullptr};

    void set_face_normal(const Ray& ray, const Vec3& outward_normal) noexcept {
        front_face = dot(ray.direction(), outward_normal) < 0.0;
        normal = front_face ? outward_normal : -outward_normal;
    }
};

}  // namespace pt
