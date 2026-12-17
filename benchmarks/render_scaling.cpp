#include <algorithm>
#include <bit>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <locale>
#include <numeric>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "pathtracer/geometry/accelerator.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/renderer.hpp"
#include "pathtracer/scenes/scene.hpp"
#include "render_work.hpp"

namespace {

using Clock = std::chrono::steady_clock;

struct Options {
    std::string_view scene{"materials"};
    pt::AccelerationMode accelerator{pt::AccelerationMode::bvh};
    std::optional<int> width;
    std::optional<int> samples;
    std::optional<int> depth;
    std::optional<int> warmups;
    std::optional<int> repetitions;
    std::optional<std::vector<int>> workers;
    std::uint64_t seed{42};
    std::uint64_t order_seed{42};
    bool quick{false};
    bool help{false};
};

struct Participants {
    int requested;
    std::size_t effective;
    bool clipped;
    std::vector<double> measured_seconds;
};

struct Trial {
    std::size_t configuration;
    int repetition;
    bool warmup;
    double seconds;
};

constexpr std::string_view usage =
    "Usage: pathtracer_render_scaling [options]\n"
    "  --scene <name>       materials, cornell, triangles, mesh, or mesh-benchmark\n"
    "  --accel <linear|bvh> Traversal mode (default: bvh)\n"
    "  --width <pixels>     Image width (default: 160)\n"
    "  --samples <count>    Samples per pixel (default: 8)\n"
    "  --depth <bounces>    Maximum path depth (default: 8)\n"
    "  --seed <integer>     Render seed (default: 42)\n"
    "  --threads <list>     Unique comma-separated counts in 0..256 (default: 1,2,4,8,16)\n"
    "  --warmups <count>    Warm-ups per configuration (default: 1)\n"
    "  --repetitions <n>    Measured runs per configuration (default: 5)\n"
    "  --order-seed <int>   Seed for the initial configuration shuffle (default: 42)\n"
    "  --quick              Defaults to width 37, 2 spp, depth 3, 0 warm-ups,\n"
    "                       1 measured run and thread counts 1,4,256\n"
    "  --help, -h          Show this help\n"
    "CSV output includes every verified trial and a summary per configuration.\n"
    "Request 1 participant to include speedup and efficiency.\n";

template <typename Integer>
[[nodiscard]] Integer parse_integer(std::string_view text, std::string_view option,
                                    Integer minimum = 0) {
    Integer value{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() || value < minimum) {
        throw std::invalid_argument("Invalid integer for " + std::string{option} + ": " +
                                    std::string{text});
    }
    return value;
}

[[nodiscard]] std::vector<int> parse_workers(std::string_view list) {
    std::vector<int> workers;
    for (;;) {
        const auto comma = list.find(',');
        const int count = parse_integer<int>(list.substr(0, comma), "--threads");
        if (!pt::detail::valid_worker_count(count) ||
            std::find(workers.begin(), workers.end(), count) != workers.end()) {
            throw std::invalid_argument("--threads requires unique counts from 0 to 256");
        }
        workers.push_back(count);
        if (comma == std::string_view::npos) {
            return workers;
        }
        list.remove_prefix(comma + 1U);
    }
}

[[nodiscard]] Options parse_options(int argc, const char* const* argv) {
    Options options{};
    for (int index = 1; index < argc; ++index) {
        const std::string_view option{argv[index]};
        if (option == "--quick") {
            options.quick = true;
            continue;
        }
        if (option == "--help" || option == "-h") {
            options.help = true;
            continue;
        }
        const auto argument = [&]() -> std::string_view {
            if (index + 1 == argc) {
                throw std::invalid_argument("Missing value after " + std::string{option});
            }
            return argv[++index];
        };
        if (option == "--scene") {
            options.scene = argument();
        } else if (option == "--accel") {
            options.accelerator = pt::parse_acceleration_mode(argument());
        } else if (option == "--width") {
            options.width = parse_integer<int>(argument(), option, 1);
        } else if (option == "--samples") {
            options.samples = parse_integer<int>(argument(), option, 1);
        } else if (option == "--depth") {
            options.depth = parse_integer<int>(argument(), option, 1);
        } else if (option == "--seed") {
            options.seed = parse_integer<std::uint64_t>(argument(), option);
        } else if (option == "--threads") {
            options.workers = parse_workers(argument());
        } else if (option == "--warmups") {
            options.warmups = parse_integer<int>(argument(), option);
        } else if (option == "--repetitions") {
            options.repetitions = parse_integer<int>(argument(), option, 1);
        } else if (option == "--order-seed") {
            options.order_seed = parse_integer<std::uint64_t>(argument(), option);
        } else {
            throw std::invalid_argument("Unknown benchmark option: " + std::string{option});
        }
    }
    return options;
}

void verify_image(const pt::Image& image, const pt::Image& reference, int requested) {
    if (image.width() != reference.width() || image.height() != reference.height()) {
        throw std::runtime_error("Render dimensions differ from the serial reference");
    }
    const auto bits = [](double value) { return std::bit_cast<std::uint64_t>(value); };
    for (int y = 0; y < image.height(); ++y) {
        for (int x = 0; x < image.width(); ++x) {
            const auto& actual = image.pixel(x, y);
            const auto& expected = reference.pixel(x, y);
            if (bits(actual.x()) != bits(expected.x()) || bits(actual.y()) != bits(expected.y()) ||
                bits(actual.z()) != bits(expected.z())) {
                throw std::runtime_error("Image differs from serial at (" + std::to_string(x) +
                                         ", " + std::to_string(y) + ") with --threads " +
                                         std::to_string(requested));
            }
        }
    }
}

[[nodiscard]] double median(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    const auto middle = values.size() / 2U;
    return values.size() % 2U == 0U
        ? std::midpoint(values[middle - 1U], values[middle])
        : values[middle];
}

void run_benchmark(const Options& options) {
    const pt::Scene scene = pt::make_scene(options.scene);
    auto camera_configuration = scene.camera;
    camera_configuration.image_width = options.width.value_or(options.quick ? 37 : 160);
    const pt::Camera camera{camera_configuration};
    auto render_configuration = scene.render;
    render_configuration.samples_per_pixel = options.samples.value_or(options.quick ? 2 : 8);
    render_configuration.maximum_depth = options.depth.value_or(options.quick ? 3 : 8);
    render_configuration.seed = options.seed;
    render_configuration.worker_count = 1;
    const int warmups = options.warmups.value_or(options.quick ? 0 : 1);
    const int repetitions = options.repetitions.value_or(options.quick ? 1 : 5);
    const auto workers = options.workers.value_or(options.quick ? std::vector{1, 4, 256}
                                                                  : std::vector{1, 2, 4, 8, 16});

    const auto build_start = Clock::now();
    const auto world = pt::build_accelerator(scene.world, options.accelerator);
    const double build_seconds = std::chrono::duration<double>(Clock::now() - build_start).count();
    const auto reference = pt::render(camera, *world, scene.background, render_configuration);
    const pt::detail::TileGrid grid{camera.image_width(), camera.image_height()};
    std::vector<Participants> configurations;
    for (int count : workers) {
        const auto selected =
            pt::detail::effective_worker_count(count, pt::detail::maximum_worker_count);
        const auto effective = std::min(selected, grid.count());
        configurations.push_back({count, effective, effective < selected, {}});
    }
    std::vector<std::size_t> order(configurations.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::mt19937_64 order_rng{options.order_seed};
    std::shuffle(order.begin(), order.end(), order_rng);

    std::vector<Trial> trials;
    const auto run_rounds = [&](int rounds, bool warmup) {
        for (int round = 0; round < rounds; ++round) {
            for (const auto index : order) {
                auto& participants = configurations[index];
                render_configuration.worker_count = static_cast<int>(participants.effective);
                const auto start = Clock::now();
                const auto image =
                    pt::render(camera, *world, scene.background, render_configuration);
                const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
                verify_image(image, reference, participants.requested);
                trials.push_back({index, round + 1, warmup, seconds});
                if (!warmup) {
                    participants.measured_seconds.push_back(seconds);
                }
            }
            std::rotate(order.begin(), order.begin() + 1, order.end());
        }
    };
    run_rounds(warmups, true);
    run_rounds(repetitions, false);

    std::cout.imbue(std::locale::classic());
    std::cout << std::setprecision(12)
              << "record,scene,accel,width,height,samples,depth,seed,order_seed,exposure,"
                 "work_units,build_seconds,requested,effective,clipped,round,trial_order,"
                 "render_seconds,median_seconds,min_seconds,max_seconds,mad_seconds,"
                 "speedup,efficiency,correctness\n";
    const auto write_context = [&](std::string_view record, const Participants& p) {
        std::cout << record << ',' << scene.name << ','
                  << pt::acceleration_mode_name(options.accelerator) << ',' << camera.image_width()
                  << ',' << camera.image_height() << ',' << render_configuration.samples_per_pixel
                  << ',' << render_configuration.maximum_depth << ',' << options.seed << ','
                  << options.order_seed << ',' << scene.exposure << ',' << grid.count() << ','
                  << build_seconds << ',' << p.requested << ',' << p.effective << ',' << p.clipped;
    };
    for (std::size_t position = 0; position < trials.size(); ++position) {
        const auto& trial = trials[position];
        write_context(trial.warmup ? "warmup" : "trial", configurations[trial.configuration]);
        std::cout << ',' << trial.repetition << ',' << position + 1U << ',' << trial.seconds
                  << ",,,,,,,exact\n";
    }
    const auto serial = std::find(workers.begin(), workers.end(), 1);
    const double serial_seconds = serial == workers.end()
        ? 0.0
        : median(configurations[static_cast<std::size_t>(serial - workers.begin())].measured_seconds);
    for (const auto& participants : configurations) {
        const auto& times = participants.measured_seconds;
        const auto [minimum, maximum] = std::minmax_element(times.begin(), times.end());
        const double center = median(times);
        auto deviations = times;
        for (double& value : deviations) {
            value = std::abs(value - center);
        }
        write_context("summary", participants);
        std::cout << ",,,," << center << ',' << *minimum << ',' << *maximum << ','
                  << median(deviations) << ',';
        if (serial_seconds > 0.0 && center > 0.0) {
            const double speedup = serial_seconds / center;
            std::cout << speedup << ',' << speedup / static_cast<double>(participants.effective);
        } else {
            std::cout << ',';
        }
        std::cout << ",exact\n";
    }
}

}  // namespace

int main(int argc, const char* const* argv) {
#ifdef SIGPIPE
    // Let a closed output pipe reach the stream check so stderr can report the failure.
    std::signal(SIGPIPE, SIG_IGN);
#endif
    try {
        const auto options = parse_options(argc, argv);
        if (options.help) {
            std::cout << usage;
        } else {
            run_benchmark(options);
        }
        std::cout.flush();
        if (!std::cout) {
            throw std::runtime_error("Failed to write benchmark output");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return 1;
    }
}
