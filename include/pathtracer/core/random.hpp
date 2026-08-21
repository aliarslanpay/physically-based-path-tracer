#pragma once

#include <cstdint>
#include <random>

namespace pt {

class RandomGenerator {
public:
    explicit RandomGenerator(std::uint64_t seed) noexcept : engine_{seed} {}

    [[nodiscard]] double uniform() noexcept {
        // Convert the upper 53 engine bits directly to [0, 1). Unlike
        // uniform_real_distribution, this mapping is stable across libraries.
        return static_cast<double>(engine_() >> 11U) * 0x1.0p-53;
    }

    [[nodiscard]] double uniform(double minimum, double maximum) noexcept {
        return minimum + (maximum - minimum) * uniform();
    }

private:
    std::mt19937_64 engine_;
};

[[nodiscard]] inline std::uint64_t splitmix64(std::uint64_t value) noexcept {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

[[nodiscard]] inline std::uint64_t sample_seed(std::uint64_t base_seed,
                                               int x,
                                               int y,
                                               int sample_index) noexcept {
    std::uint64_t value = splitmix64(base_seed);
    value = splitmix64(value ^ static_cast<std::uint64_t>(x));
    value = splitmix64(value ^ (static_cast<std::uint64_t>(y) << 21U));
    return splitmix64(value ^ (static_cast<std::uint64_t>(sample_index) << 42U));
}

}  // namespace pt
