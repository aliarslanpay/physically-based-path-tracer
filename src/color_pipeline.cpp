#include "pathtracer/rendering/color_pipeline.hpp"

#include <algorithm>
#include <cmath>

namespace pt {
namespace {

[[nodiscard]] double finite_nonnegative(double value) noexcept {
    return std::isfinite(value) ? std::max(0.0, value) : 0.0;
}

[[nodiscard]] Color sanitize(Color color) noexcept {
    return {finite_nonnegative(color.x()), finite_nonnegative(color.y()),
            finite_nonnegative(color.z())};
}

[[nodiscard]] double srgb_channel(double linear) noexcept {
    linear = finite_nonnegative(linear);
    if (linear <= 0.0031308) {
        return 12.92 * linear;
    }
    return 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
}

}  // namespace

Color average_samples(Color accumulated, int sample_count) noexcept {
    if (sample_count <= 0) {
        return {};
    }
    return sanitize(accumulated) / static_cast<double>(sample_count);
}

Color apply_exposure(Color linear, double exposure) noexcept {
    if (!std::isfinite(exposure) || exposure < 0.0) {
        exposure = 0.0;
    }
    return sanitize(linear) * exposure;
}

Color reinhard_tone_map(Color exposed) noexcept {
    exposed = sanitize(exposed);
    return {exposed.x() / (1.0 + exposed.x()), exposed.y() / (1.0 + exposed.y()),
            exposed.z() / (1.0 + exposed.z())};
}

Color linear_to_srgb(Color linear) noexcept {
    return {srgb_channel(linear.x()), srgb_channel(linear.y()),
            srgb_channel(linear.z())};
}

std::array<std::uint8_t, 3> quantize_rgb8(Color output) noexcept {
    const auto quantize = [](double channel) {
        if (!std::isfinite(channel)) {
            return std::uint8_t{0};
        }
        const double clamped = std::clamp(channel, 0.0, 1.0);
        return static_cast<std::uint8_t>(std::lround(255.0 * clamped));
    };
    return {quantize(output.x()), quantize(output.y()), quantize(output.z())};
}

std::array<std::uint8_t, 3> process_color(
    Color accumulated,
    int sample_count,
    const ColorPipelineConfiguration& configuration) noexcept {
    const Color averaged = average_samples(accumulated, sample_count);
    const Color exposed = apply_exposure(averaged, configuration.exposure);
    const Color tone_mapped = reinhard_tone_map(exposed);
    return quantize_rgb8(linear_to_srgb(tone_mapped));
}

}  // namespace pt
