#include <array>
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>

#include "pathtracer/core/cli.hpp"
#include "pathtracer/geometry/accelerator.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/ppm_writer.hpp"
#include "pathtracer/rendering/renderer.hpp"
#include "pathtracer/scenes/scene.hpp"

int main(int argc, const char* const* argv) {
    try {
        const auto options = pt::parse_cli(argc, argv);
        const auto& output = options.output.value();
        auto scene = pt::make_scene(options.scene);
        scene.camera.image_width = options.width.value();
        scene.render.samples_per_pixel = options.samples.value();
        scene.render.maximum_depth = options.depth.value();
        scene.render.seed = options.seed.value();
        scene.render.worker_count = options.threads.value();
        const pt::Camera camera{scene.camera};
        const auto world = pt::build_accelerator(scene.world,
                                                pt::parse_acceleration_mode(options.accelerator));
        const auto image = pt::render(camera, *world, scene.background, scene.render);
        std::ofstream bits{output + ".bits", std::ios::binary};
        bits.exceptions(std::ios::badbit | std::ios::failbit);
        bits << image.width() << ' ' << image.height() << '\n';
        for (int y = 0; y < image.height(); ++y) {
            for (int x = 0; x < image.width(); ++x) {
                const auto& c = image.pixel(x, y);
                const std::array values{std::bit_cast<std::uint64_t>(c.x()),
                                        std::bit_cast<std::uint64_t>(c.y()),
                                        std::bit_cast<std::uint64_t>(c.z())};
                bits.write(reinterpret_cast<const char*>(values.data()), sizeof(values));
            }
        }
        bits.close();
        pt::write_ppm(output + ".ppm", image, scene.render.samples_per_pixel,
                      {.exposure = scene.exposure});
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
