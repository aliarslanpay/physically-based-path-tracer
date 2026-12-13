#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace pt {

struct CliOptions {
    std::string scene{"materials"};
    std::string accelerator{"bvh"};
    std::optional<int> width;
    std::optional<int> samples;
    std::optional<int> depth;
    std::optional<std::uint64_t> seed;
    std::optional<double> exposure;
    std::optional<std::string> output;
    bool show_help{false};
    std::optional<int> threads;
};

[[nodiscard]] CliOptions parse_cli(int argc, const char* const* argv);
[[nodiscard]] std::string usage(const std::string& executable_name);

}  // namespace pt
