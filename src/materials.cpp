#include "pathtracer/materials/standard_materials.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pathtracer/core/sampling.hpp"

namespace pt {
namespace {

[[nodiscard]] double sanitize_reflectance(double value) noexcept {
    return std::isfinite(value) ? std::clamp(value, 0.0, 1.0) : 0.0;
}

[[nodiscard]] Color sanitize_albedo(const Color& color) noexcept {
    return {sanitize_reflectance(color.x()), sanitize_reflectance(color.y()),
            sanitize_reflectance(color.z())};
}

[[nodiscard]] double sanitize_radiance(double value) noexcept {
    return std::isfinite(value) ? std::max(0.0, value) : 0.0;
}

}  // namespace

Color Material::emitted(const Ray&, const HitRecord&) const noexcept { return {}; }

Lambertian::Lambertian(Color albedo) noexcept : albedo_{sanitize_albedo(albedo)} {}

std::optional<ScatterRecord> Lambertian::scatter(const Ray&,
                                                 const HitRecord& hit,
                                                 RandomGenerator& rng) const {
    const OrthonormalBasis basis{hit.normal};
    Vec3 direction = basis.local(cosine_weighted_hemisphere(rng)).normalized();
    if (direction.near_zero()) {
        direction = hit.normal;
    }
    return ScatterRecord{spawn_ray(hit.point, hit.normal, direction), albedo_};
}

Metal::Metal(Color albedo, double roughness) noexcept
    : albedo_{sanitize_albedo(albedo)},
      roughness_{std::isfinite(roughness) ? std::clamp(roughness, 0.0, 1.0) : 0.0} {}

std::optional<ScatterRecord> Metal::scatter(const Ray& incoming,
                                            const HitRecord& hit,
                                            RandomGenerator& rng) const {
    const Vec3 unit_direction = incoming.direction().normalized();
    if (unit_direction.near_zero()) {
        return std::nullopt;
    }
    const Vec3 direction =
        reflect(unit_direction, hit.normal) + roughness_ * random_in_unit_sphere(rng);
    if (!direction.is_finite() || direction.near_zero() || dot(direction, hit.normal) <= 0.0) {
        return std::nullopt;
    }
    return ScatterRecord{spawn_ray(hit.point, hit.normal, direction.normalized()), albedo_};
}

Dielectric::Dielectric(double refractive_index) : refractive_index_{refractive_index} {
    if (!std::isfinite(refractive_index_) || refractive_index_ <= 0.0) {
        throw std::invalid_argument("Dielectric refractive index must be positive and finite");
    }
}

double Dielectric::fresnel_reflectance(double cosine,
                                       double refractive_index) noexcept {
    cosine = std::clamp(cosine, 0.0, 1.0);
    const double ratio = (1.0 - refractive_index) / (1.0 + refractive_index);
    const double base = ratio * ratio;
    return base + (1.0 - base) * std::pow(1.0 - cosine, 5.0);
}

std::optional<ScatterRecord> Dielectric::scatter(const Ray& incoming,
                                                 const HitRecord& hit,
                                                 RandomGenerator& rng) const {
    const Vec3 unit_direction = incoming.direction().normalized();
    if (unit_direction.near_zero()) {
        return std::nullopt;
    }

    const double eta_ratio = hit.front_face ? (1.0 / refractive_index_)
                                            : refractive_index_;
    const double cosine = std::min(dot(-unit_direction, hit.normal), 1.0);
    const double sine = std::sqrt(std::max(0.0, 1.0 - cosine * cosine));
    const bool total_internal_reflection = eta_ratio * sine > 1.0;

    Vec3 direction{};
    const bool choose_reflection =
        total_internal_reflection ||
        fresnel_reflectance(cosine, eta_ratio) > rng.uniform();
    if (choose_reflection || !refract(unit_direction, hit.normal, eta_ratio, direction)) {
        direction = reflect(unit_direction, hit.normal);
    }

    return ScatterRecord{spawn_ray(hit.point, hit.normal, direction), {1.0, 1.0, 1.0}};
}

Emissive::Emissive(Color radiance, bool two_sided) noexcept
    : radiance_{sanitize_radiance(radiance.x()), sanitize_radiance(radiance.y()),
                sanitize_radiance(radiance.z())},
      two_sided_{two_sided} {}

Color Emissive::emitted(const Ray&, const HitRecord& hit) const noexcept {
    return (two_sided_ || hit.front_face) ? radiance_ : Color{};
}

std::optional<ScatterRecord> Emissive::scatter(const Ray&,
                                               const HitRecord&,
                                               RandomGenerator&) const {
    return std::nullopt;
}

}  // namespace pt
