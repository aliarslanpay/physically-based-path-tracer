#include "pathtracer/rendering/image.hpp"

#include <stdexcept>

namespace pt {

Image::Image(int width, int height) : width_{width}, height_{height} {
    if (width_ <= 0 || height_ <= 0) {
        throw std::invalid_argument("Image dimensions must be positive");
    }
    pixels_.resize(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_));
}

std::size_t Image::index(int x, int y) const {
    if (x < 0 || x >= width_ || y < 0 || y >= height_) {
        throw std::out_of_range("Image pixel coordinates are out of range");
    }
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(x);
}

const Color& Image::pixel(int x, int y) const { return pixels_[index(x, y)]; }

void Image::set_pixel(int x, int y, Color value) { pixels_[index(x, y)] = value; }

}  // namespace pt
