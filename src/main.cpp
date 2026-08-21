#include <chrono>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>

#include "pathtracer/core/cli.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/ppm_writer.hpp"
#include "pathtracer/rendering/renderer.hpp"
#include "pathtracer/scenes/scene.hpp"

int main(int argc, const char* const* argv) {
    try {
        const pt::CliOptions options = pt::parse_cli(argc, argv);
        if (options.show_help) {
            std::cout << pt::usage(argv[0]);
            return 0;
        }

        pt::Scene scene = pt::make_scene(options.scene);
        if (options.width) {
            scene.camera.image_width = *options.width;
        }
        if (options.samples) {
            scene.render.samples_per_pixel = *options.samples;
        }
        if (options.depth) {
            scene.render.maximum_depth = *options.depth;
        }
        if (options.seed) {
            scene.render.seed = *options.seed;
        }
        if (options.exposure) {
            scene.exposure = *options.exposure;
        }
        const std::filesystem::path output_path =
            options.output ? *options.output : scene.default_output;

        const pt::Camera camera{scene.camera};
        std::cout << "Rendering '" << scene.name << "' at " << camera.image_width() << 'x'
                  << camera.image_height() << ", " << scene.render.samples_per_pixel
                  << " spp, depth " << scene.render.maximum_depth << ", seed "
                  << scene.render.seed << "...\n";

        const auto start = std::chrono::steady_clock::now();
        const pt::Image image =
            pt::render(camera, scene.world, scene.background, scene.render);
        pt::write_ppm(output_path, image, scene.render.samples_per_pixel,
                      {.exposure = scene.exposure});
        const double seconds = std::chrono::duration<double>(
                                   std::chrono::steady_clock::now() - start)
                                   .count();

        std::cout << "Wrote " << output_path.string() << " in " << std::fixed
                  << std::setprecision(2) << seconds << " s\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << "\n\n" << pt::usage(argv[0]);
        return 1;
    }
}
