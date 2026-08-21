#include "pathtracer/rendering/ppm_writer.hpp"

#include <fstream>
#include <stdexcept>

namespace pt {

void write_ppm(const std::filesystem::path& path,
               const Image& accumulated_image,
               int sample_count,
               const ColorPipelineConfiguration& color_configuration) {
    if (sample_count <= 0) {
        throw std::invalid_argument("PPM output requires a positive sample count");
    }
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }

    std::ofstream output{path, std::ios::binary};
    if (!output) {
        throw std::runtime_error("Unable to open output file: " + path.string());
    }

    output << "P6\n" << accumulated_image.width() << ' ' << accumulated_image.height()
           << "\n255\n";
    for (int y = 0; y < accumulated_image.height(); ++y) {
        for (int x = 0; x < accumulated_image.width(); ++x) {
            const auto encoded = process_color(accumulated_image.pixel(x, y), sample_count,
                                               color_configuration);
            output.write(reinterpret_cast<const char*>(encoded.data()),
                         static_cast<std::streamsize>(encoded.size()));
        }
    }
    if (!output) {
        throw std::runtime_error("Failed while writing output file: " + path.string());
    }
}

}  // namespace pt
