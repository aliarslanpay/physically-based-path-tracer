#include "pathtracer/core/cli.hpp"

#include <charconv>
#include <cmath>
#include <stdexcept>
#include <string_view>

#include "render_work.hpp"

namespace pt {
namespace {

[[nodiscard]] std::string_view value_after(const std::string_view option,
                                           int& index,
                                           int argc,
                                           const char* const* argv) {
    if (index + 1 >= argc) {
        throw std::invalid_argument("Missing value after " + std::string{option});
    }
    ++index;
    return argv[index];
}

template <typename Integer>
[[nodiscard]] Integer parse_integer(std::string_view text, std::string_view option) {
    Integer result{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), result);
    if (error != std::errc{} || end != text.data() + text.size()) {
        throw std::invalid_argument("Invalid integer for " + std::string{option} + ": " +
                                    std::string{text});
    }
    return result;
}

[[nodiscard]] double parse_double(std::string_view text, std::string_view option) {
    double result{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), result);
    if (error != std::errc{} || end != text.data() + text.size() ||
        !std::isfinite(result)) {
        throw std::invalid_argument("Invalid number for " + std::string{option} + ": " +
                                    std::string{text});
    }
    return result;
}

}  // namespace

CliOptions parse_cli(int argc, const char* const* argv) {
    CliOptions options{};
    for (int index = 1; index < argc; ++index) {
        const std::string_view option{argv[index]};
        if (option == "--help" || option == "-h") {
            options.show_help = true;
        } else if (option == "--scene") {
            options.scene = value_after(option, index, argc, argv);
        } else if (option == "--accel") {
            options.accelerator = value_after(option, index, argc, argv);
        } else if (option == "--width") {
            options.width = parse_integer<int>(value_after(option, index, argc, argv), option);
        } else if (option == "--samples") {
            options.samples = parse_integer<int>(value_after(option, index, argc, argv), option);
        } else if (option == "--depth") {
            options.depth = parse_integer<int>(value_after(option, index, argc, argv), option);
        } else if (option == "--threads") {
            options.threads = parse_integer<int>(value_after(option, index, argc, argv), option);
        } else if (option == "--seed") {
            options.seed = parse_integer<std::uint64_t>(
                value_after(option, index, argc, argv), option);
        } else if (option == "--exposure") {
            options.exposure = parse_double(value_after(option, index, argc, argv), option);
        } else if (option == "--output") {
            options.output = std::string{value_after(option, index, argc, argv)};
        } else {
            throw std::invalid_argument("Unknown option: " + std::string{option});
        }
    }

    if (options.width && *options.width <= 0) {
        throw std::invalid_argument("--width must be positive");
    }
    if (options.samples && *options.samples <= 0) {
        throw std::invalid_argument("--samples must be positive");
    }
    if (options.depth && *options.depth <= 0) {
        throw std::invalid_argument("--depth must be positive");
    }
    if (options.threads && !detail::valid_worker_count(*options.threads)) {
        throw std::invalid_argument("--threads must be between 0 and " +
                                    std::to_string(detail::maximum_worker_count));
    }
    if (options.exposure && *options.exposure < 0.0) {
        throw std::invalid_argument("--exposure must be non-negative");
    }
    if (options.output && options.output->empty()) {
        throw std::invalid_argument("--output must not be empty");
    }
    return options;
}

std::string usage(const std::string& executable_name) {
    return "Physically Based Path Tracer in Modern C++\n\n"
           "Usage:\n  " +
           executable_name +
           " [options]\n\n"
           "Options:\n"
           "  --scene <name>                         materials, cornell, triangles,\n"
           "                                           mesh, or mesh-benchmark\n"
           "  --accel <linear|bvh>                  Traversal mode (default: bvh)\n"
           "  --width <pixels>                       Image width override\n"
           "  --samples <count>                      Samples per pixel override\n"
           "  --depth <bounces>                      Maximum path depth override\n"
           "  --threads <count>                      Total render participants (0..256)\n"
           "                                           Default 1. Use 0 for automatic\n"
           "  --seed <integer>                       Deterministic base seed override\n"
           "  --exposure <value>                     Non-negative exposure multiplier\n"
           "  --output <path.ppm>                    Output path override\n"
           "  --help, -h                             Show this help\n";
}

}  // namespace pt
