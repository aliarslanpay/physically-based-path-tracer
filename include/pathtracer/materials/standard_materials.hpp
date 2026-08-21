#pragma once

#include "pathtracer/materials/material.hpp"

namespace pt {

class Lambertian final : public Material {
public:
    explicit Lambertian(Color albedo) noexcept;

    [[nodiscard]] std::optional<ScatterRecord> scatter(
        const Ray& incoming,
        const HitRecord& hit,
        RandomGenerator& rng) const override;

private:
    Color albedo_;
};

class Metal final : public Material {
public:
    Metal(Color albedo, double roughness) noexcept;

    [[nodiscard]] std::optional<ScatterRecord> scatter(
        const Ray& incoming,
        const HitRecord& hit,
        RandomGenerator& rng) const override;

    [[nodiscard]] double roughness() const noexcept { return roughness_; }

private:
    Color albedo_;
    double roughness_;
};

class Dielectric final : public Material {
public:
    explicit Dielectric(double refractive_index);

    [[nodiscard]] std::optional<ScatterRecord> scatter(
        const Ray& incoming,
        const HitRecord& hit,
        RandomGenerator& rng) const override;

    [[nodiscard]] static double fresnel_reflectance(double cosine,
                                                    double refractive_index) noexcept;

private:
    double refractive_index_;
};

class Emissive final : public Material {
public:
    explicit Emissive(Color radiance, bool two_sided = false) noexcept;

    [[nodiscard]] Color emitted(const Ray& incoming,
                                const HitRecord& hit) const noexcept override;
    [[nodiscard]] std::optional<ScatterRecord> scatter(
        const Ray& incoming,
        const HitRecord& hit,
        RandomGenerator& rng) const override;

private:
    Color radiance_;
    bool two_sided_;
};

}  // namespace pt
