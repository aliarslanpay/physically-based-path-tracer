#pragma once

#include <cstdint>

#include "pathtracer/geometry/hittable.hpp"
#include "pathtracer/rendering/background.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/image.hpp"

namespace pt {

struct RenderConfiguration {
    int samples_per_pixel{16};
    int maximum_depth{8};
    std::uint64_t seed{42};
};

[[nodiscard]] Color trace_path(Ray ray,
                               const Hittable& world,
                               const Background& background,
                               int maximum_depth,
                               RandomGenerator& rng) noexcept;

[[nodiscard]] Image render(const Camera& camera,
                           const Hittable& world,
                           const Background& background,
                           const RenderConfiguration& configuration);

}  // namespace pt
