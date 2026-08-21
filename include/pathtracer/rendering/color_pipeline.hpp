#pragma once

#include <array>
#include <cstdint>

#include "pathtracer/core/vec3.hpp"

namespace pt {

struct ColorPipelineConfiguration {
    double exposure{1.0};
};

[[nodiscard]] Color average_samples(Color accumulated, int sample_count) noexcept;
[[nodiscard]] Color apply_exposure(Color linear, double exposure) noexcept;
[[nodiscard]] Color reinhard_tone_map(Color exposed) noexcept;
[[nodiscard]] Color linear_to_srgb(Color linear) noexcept;
[[nodiscard]] std::array<std::uint8_t, 3> quantize_rgb8(Color output) noexcept;
[[nodiscard]] std::array<std::uint8_t, 3> process_color(
    Color accumulated,
    int sample_count,
    const ColorPipelineConfiguration& configuration) noexcept;

}  // namespace pt
