#include "pathtracer/geometry/hittable_list.hpp"
#include "pathtracer/geometry/sphere.hpp"
#include "pathtracer/geometry/triangle.hpp"

#include <cmath>
#include <stdexcept>

#include "pathtracer/core/constants.hpp"
#include "pathtracer/materials/material.hpp"

namespace pt {

Sphere::Sphere(Point3 center, double radius, std::shared_ptr<const Material> material)
    : center_{center}, radius_{radius}, material_{std::move(material)} {
    if (!center_.is_finite() || !std::isfinite(radius_) || radius_ <= 0.0) {
        throw std::invalid_argument("Sphere requires a finite center and positive radius");
    }
    if (!material_) {
        throw std::invalid_argument("Sphere requires a material");
    }
    const Vec3 radius_vector{radius_, radius_, radius_};
    bounding_box_ = Aabb{center_ - radius_vector, center_ + radius_vector};
}

bool Sphere::hit(const Ray& ray,
                 const Interval& ray_t,
                 HitRecord& record) const noexcept {
    const double a = ray.direction().length_squared();
    if (!std::isfinite(a) ||
        a <= constants::direction_epsilon * constants::direction_epsilon) {
        return false;
    }

    const Vec3 center_to_origin = center_ - ray.origin();
    const double half_b = dot(ray.direction(), center_to_origin);
    const double c = center_to_origin.length_squared() - radius_ * radius_;
    const double discriminant = half_b * half_b - a * c;
    if (!std::isfinite(discriminant) || discriminant < 0.0) {
        return false;
    }

    const double square_root = std::sqrt(std::max(0.0, discriminant));
    double root = (half_b - square_root) / a;
    if (!ray_t.surrounds(root)) {
        root = (half_b + square_root) / a;
        if (!ray_t.surrounds(root)) {
            return false;
        }
    }

    record.t = root;
    record.point = ray.at(root);
    const Vec3 outward_normal = (record.point - center_) / radius_;
    record.set_face_normal(ray, outward_normal);
    record.material = material_.get();
    return true;
}

Triangle::Triangle(Point3 first,
                   Point3 second,
                   Point3 third,
                   std::shared_ptr<const Material> material)
    : first_{first},
      edge_one_{second - first},
      edge_two_{third - first},
      material_{std::move(material)} {
    if (!first.is_finite() || !second.is_finite() || !third.is_finite()) {
        throw std::invalid_argument("Triangle vertices must be finite");
    }
    const Vec3 area_vector = cross(edge_one_, edge_two_);
    if (area_vector.length_squared() <= constants::degenerate_area_squared) {
        throw std::invalid_argument("Triangle vertices must not be degenerate");
    }
    if (!material_) {
        throw std::invalid_argument("Triangle requires a material");
    }
    outward_normal_ = area_vector.normalized();
    const Point3 second_point = first_ + edge_one_;
    const Point3 third_point = first_ + edge_two_;
    const Point3 minimum{std::min({first_.x(), second_point.x(), third_point.x()}),
                         std::min({first_.y(), second_point.y(), third_point.y()}),
                         std::min({first_.z(), second_point.z(), third_point.z()})};
    const Point3 maximum{std::max({first_.x(), second_point.x(), third_point.x()}),
                         std::max({first_.y(), second_point.y(), third_point.y()}),
                         std::max({first_.z(), second_point.z(), third_point.z()})};
    bounding_box_ = Aabb{minimum, maximum}.padded(constants::minimum_bounding_box_extent);
}

bool Triangle::hit(const Ray& ray,
                   const Interval& ray_t,
                   HitRecord& record) const noexcept {
    const Vec3 determinant_vector = cross(ray.direction(), edge_two_);
    const double determinant = dot(edge_one_, determinant_vector);
    const double determinant_scale =
        std::sqrt(edge_one_.length_squared() * determinant_vector.length_squared());
    if (!std::isfinite(determinant) || determinant_scale <= 0.0 ||
        std::abs(determinant) <=
            constants::triangle_parallel_epsilon * determinant_scale) {
        return false;
    }

    const double inverse_determinant = 1.0 / determinant;
    const Vec3 first_to_origin = ray.origin() - first_;
    const double u = dot(first_to_origin, determinant_vector) * inverse_determinant;
    if (u < -constants::triangle_barycentric_epsilon ||
        u > 1.0 + constants::triangle_barycentric_epsilon) {
        return false;
    }

    const Vec3 cross_vector = cross(first_to_origin, edge_one_);
    const double v = dot(ray.direction(), cross_vector) * inverse_determinant;
    if (v < -constants::triangle_barycentric_epsilon ||
        u + v > 1.0 + constants::triangle_barycentric_epsilon) {
        return false;
    }

    const double t = dot(edge_two_, cross_vector) * inverse_determinant;
    if (!std::isfinite(t) || !ray_t.surrounds(t)) {
        return false;
    }

    record.t = t;
    record.point = ray.at(t);
    record.set_face_normal(ray, outward_normal_);
    record.material = material_.get();
    return true;
}

bool HittableList::hit(const Ray& ray,
                       const Interval& ray_t,
                       HitRecord& record) const noexcept {
    HitRecord candidate{};
    bool hit_anything = false;
    double closest = ray_t.maximum();

    for (const auto& object : objects_) {
        if (object->hit(ray, {ray_t.minimum(), closest}, candidate)) {
            hit_anything = true;
            closest = candidate.t;
            record = candidate;
        }
    }
    return hit_anything;
}

HittableList::HittableList(std::vector<Object> objects) : objects_{std::move(objects)} {
    for (const auto& object : objects_) {
        if (!object) {
            throw std::invalid_argument("HittableList cannot contain null geometry");
        }
    }
}

Aabb HittableList::bounding_box() const noexcept {
    Aabb bounds{};
    for (const auto& object : objects_) {
        bounds = Aabb::surrounding(bounds, object->bounding_box());
    }
    return bounds;
}

}  // namespace pt
