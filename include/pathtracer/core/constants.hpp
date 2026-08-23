#pragma once

namespace pt::constants {

inline constexpr double pi = 3.141592653589793238462643383279502884;
inline constexpr double direction_epsilon = 1.0e-12;
inline constexpr double near_zero_epsilon = 1.0e-10;
inline constexpr double triangle_parallel_epsilon = 1.0e-10;
inline constexpr double triangle_barycentric_epsilon = 1.0e-12;
inline constexpr double degenerate_area_squared = 1.0e-24;
inline constexpr double ray_origin_offset = 1.0e-4;
inline constexpr double minimum_hit_distance = 1.0e-6;
inline constexpr double minimum_bounding_box_extent = 1.0e-6;

}  // namespace pt::constants
