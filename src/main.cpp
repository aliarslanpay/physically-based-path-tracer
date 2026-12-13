#include <chrono>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>

#include "pathtracer/core/cli.hpp"
#include "pathtracer/geometry/accelerator.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/ppm_writer.hpp"
#include "pathtracer/rendering/renderer.hpp"
#include "pathtracer/scenes/scene.hpp"
#include "render_work.hpp"

int main(int argc, const char* const* argv) {
    try {
        const pt::CliOptions options = pt::parse_cli(argc, argv);
        if (options.show_help) {
            std::cout << pt::usage(argv[0]);
            return 0;
        }

        const pt::AccelerationMode acceleration_mode =
            pt::parse_acceleration_mode(options.accelerator);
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
        if (options.threads) {
            scene.render.worker_count = *options.threads;
        }
        if (options.seed) {
            scene.render.seed = *options.seed;
        }
        if (options.exposure) {
            scene.exposure = *options.exposure;
        }
        const std::filesystem::path output_path =
            options.output ? *options.output : scene.default_output;

        const auto build_start = std::chrono::steady_clock::now();
        const std::unique_ptr<pt::Hittable> world =
            pt::build_accelerator(scene.world, acceleration_mode);
        const double build_seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - build_start)
                .count();
        const pt::Camera camera{scene.camera};
        const int requested_workers = scene.render.worker_count;
        const pt::detail::TileGrid tiles{camera.image_width(), camera.image_height()};
        const auto participants = pt::detail::effective_worker_count(requested_workers,
                                                                     tiles.count());
        scene.render.worker_count = static_cast<int>(participants);
        std::cout << "Rendering '" << scene.name << "' at " << camera.image_width() << 'x'
                  << camera.image_height() << ", " << scene.render.samples_per_pixel
                  << " spp, depth " << scene.render.maximum_depth << ", seed "
                  << scene.render.seed << ", accelerator "
                  << pt::acceleration_mode_name(acceleration_mode) << "...\n";
        std::cout << "Render participants: requested=" << requested_workers;
        if (requested_workers == 0) {
            std::cout << " (auto)";
        }
        std::cout << ", effective=" << participants << '\n';
        std::cout << "Acceleration build time: " << std::fixed << std::setprecision(6)
                  << build_seconds << " s\n";

        const auto render_start = std::chrono::steady_clock::now();
        const pt::Image image =
            pt::render(camera, *world, scene.background, scene.render);
        const double render_seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - render_start)
                .count();
        const auto write_start = std::chrono::steady_clock::now();
        pt::write_ppm(output_path, image, scene.render.samples_per_pixel,
                      {.exposure = scene.exposure});
        const double write_seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - write_start)
                .count();

        std::cout << "Render time: " << std::fixed << std::setprecision(6)
                  << render_seconds << " s\n";
        std::cout << "Wrote " << output_path.string() << " in " << write_seconds
                  << " s (encoding and I/O)\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << "\n\n" << pt::usage(argv[0]);
        return 1;
    } catch (...) {
        std::cerr << "error: Rendering failed with an unknown exception\n";
        return 1;
    }
}
