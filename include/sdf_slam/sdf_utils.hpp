#pragma once

#include <cmath>
#include <Eigen/Dense>

namespace sdf_slam {
namespace utils {

/**
 * @brief Converts world coordinates (x, y) to grid indices (col, row).
 */
inline void world_to_grid(float x, float y, float origin_x, float origin_y, float resolution, int& col, int& row) {
    col = static_cast<int>(std::floor((x - origin_x) / resolution));
    row = static_cast<int>(std::floor((y - origin_y) / resolution));
}

/**
 * @brief Converts grid indices (col, row) to world coordinates (x, y).
 */
inline void grid_to_world(int col, int row, float origin_x, float origin_y, float resolution, float& x, float& y) {
    x = origin_x + (col + 0.5f) * resolution;
    y = origin_y + (row + 0.5f) * resolution;
}

/**
 * @brief Bilinear interpolation for a 2D grid.
 */
inline float bilinear_interpolate(float x, float y, float v00, float v10, float v01, float v11) {
    // x and y are the fractional parts [0, 1]
    float c0 = v00 * (1.0f - x) + v10 * x;
    float c1 = v01 * (1.0f - x) + v11 * x;
    return c0 * (1.0f - y) + c1 * y;
}

/**
 * @brief Wrap angle to [-pi, pi]
 */
inline float normalize_angle(float angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

} // namespace utils
} // namespace sdf_slam
