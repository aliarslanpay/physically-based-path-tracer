#pragma once

#include <filesystem>

#include "pathtracer/rendering/color_pipeline.hpp"
#include "pathtracer/rendering/image.hpp"

namespace pt {

void write_ppm(const std::filesystem::path& path,
               const Image& accumulated_image,
               int sample_count,
               const ColorPipelineConfiguration& color_configuration);

}  // namespace pt
