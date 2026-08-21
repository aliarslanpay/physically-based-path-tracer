#pragma once

#include <optional>

#include "pathtracer/core/random.hpp"
#include "pathtracer/core/ray.hpp"
#include "pathtracer/geometry/hit_record.hpp"

namespace pt {

struct ScatterRecord {
    Ray ray{};
    Color attenuation{1.0, 1.0, 1.0};
};

class Material {
public:
    virtual ~Material() = default;

    [[nodiscard]] virtual Color emitted(const Ray& incoming,
                                        const HitRecord& hit) const noexcept;
    [[nodiscard]] virtual std::optional<ScatterRecord> scatter(
        const Ray& incoming,
        const HitRecord& hit,
        RandomGenerator& rng) const = 0;
};

}  // namespace pt
