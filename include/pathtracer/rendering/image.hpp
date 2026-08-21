#pragma once

#include <cstddef>
#include <vector>

#include "pathtracer/core/vec3.hpp"

namespace pt {

class Image {
public:
    Image(int width, int height);

    [[nodiscard]] int width() const noexcept { return width_; }
    [[nodiscard]] int height() const noexcept { return height_; }
    [[nodiscard]] std::size_t pixel_count() const noexcept { return pixels_.size(); }

    [[nodiscard]] const Color& pixel(int x, int y) const;
    void set_pixel(int x, int y, Color value);

private:
    [[nodiscard]] std::size_t index(int x, int y) const;

    int width_;
    int height_;
    std::vector<Color> pixels_;
};

}  // namespace pt
