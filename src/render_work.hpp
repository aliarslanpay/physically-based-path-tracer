#pragma once

#include <algorithm>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

namespace pt::detail {

inline constexpr int maximum_worker_count = 256;

struct PixelBounds {
    int x_begin;
    int y_begin;
    int x_end;
    int y_end;
};

class TileGrid {
public:
    TileGrid(int width, int height) {
        if (width <= 0 || height <= 0) {
            throw std::invalid_argument("Image dimensions must be positive");
        }
        if (!std::in_range<std::size_t>(width) || !std::in_range<std::size_t>(height)) {
            throw std::length_error("Image dimensions exceed the supported size");
        }
        width_ = static_cast<std::size_t>(width);
        height_ = static_cast<std::size_t>(height);
        if (width_ > std::numeric_limits<std::size_t>::max() / height_) {
            throw std::length_error("Image pixel count exceeds the supported size");
        }
        columns_ = 1U + (width_ - 1U) / tile_edge;
        // Each grid extent is at most the corresponding image extent.
        count_ = columns_ * (1U + (height_ - 1U) / tile_edge);
    }

    [[nodiscard]] std::size_t count() const noexcept { return count_; }

    [[nodiscard]] PixelBounds bounds(std::size_t index) const noexcept {
        const std::size_t x = (index % columns_) * tile_edge;
        const std::size_t y = (index / columns_) * tile_edge;
        return {static_cast<int>(x), static_cast<int>(y),
                static_cast<int>(x + std::min(tile_edge, width_ - x)),
                static_cast<int>(y + std::min(tile_edge, height_ - y))};
    }

private:
    static constexpr std::size_t tile_edge = 16U;
    std::size_t width_;
    std::size_t height_;
    std::size_t columns_;
    std::size_t count_;
};

[[nodiscard]] inline bool valid_worker_count(int requested) noexcept {
    return requested >= 0 && requested <= maximum_worker_count;
}

[[nodiscard]] inline std::size_t effective_worker_count(int requested,
                                                        std::size_t tile_count,
                                                        unsigned hardware_hint) {
    if (!valid_worker_count(requested)) {
        throw std::invalid_argument("Render worker count must be between 0 and 256");
    }
    const unsigned selected = requested == 0
        ? std::clamp(hardware_hint, 1U, static_cast<unsigned>(maximum_worker_count))
        : static_cast<unsigned>(requested);
    return std::min(tile_count, static_cast<std::size_t>(selected));
}

[[nodiscard]] std::size_t effective_worker_count(int requested, std::size_t tile_count);

}  // namespace pt::detail
