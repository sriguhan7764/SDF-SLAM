#include "sdf_slam/sdf_map.hpp"
#include "sdf_slam/sdf_utils.hpp"
#include <iostream>
#include <fstream>
#include <algorithm>

namespace sdf_slam {

SdfMap::SdfMap(float resolution, int initial_width, int initial_height, float trunc_dist)
    : resolution_(resolution),
      width_(initial_width),
      height_(initial_height),
      trunc_dist_(trunc_dist) {
    // Initialize origin to center of map
    origin_x_ = -(width_ * resolution_) / 2.0f;
    origin_y_ = -(height_ * resolution_) / 2.0f;

    // Initialize all cells to trunc_dist (unexplored)
    data_.resize(width_ * height_, trunc_dist_);
    weights_.resize(width_ * height_, 0.0f);
}

int SdfMap::get_index(int col, int row) const {
    return row * width_ + col;
}

bool SdfMap::is_valid(int col, int row) const {
    return col >= 0 && col < width_ && row >= 0 && row < height_;
}

void SdfMap::resize_if_needed(float min_x, float min_y, float max_x, float max_y) {
    // Check if bounds exceed current map
    int min_col, min_row, max_col, max_row;
    utils::world_to_grid(min_x, min_y, origin_x_, origin_y_, resolution_, min_col, min_row);
    utils::world_to_grid(max_x, max_y, origin_x_, origin_y_, resolution_, max_col, max_row);

    // Padding
    const int pad = 100;
    
    bool needs_resize = false;
    int new_origin_col = 0;
    int new_origin_row = 0;
    int new_width = width_;
    int new_height = height_;

    if (min_col < pad) {
        new_origin_col = min_col - pad;
        new_width += -new_origin_col;
        needs_resize = true;
    }
    if (min_row < pad) {
        new_origin_row = min_row - pad;
        new_height += -new_origin_row;
        needs_resize = true;
    }
    if (max_col > width_ - pad) {
        new_width += (max_col - (width_ - pad)) + pad;
        needs_resize = true;
    }
    if (max_row > height_ - pad) {
        new_height += (max_row - (height_ - pad)) + pad;
        needs_resize = true;
    }

    if (!needs_resize) return;

    // Create new map arrays
    std::vector<float> new_data(new_width * new_height, trunc_dist_);
    std::vector<float> new_weights(new_width * new_height, 0.0f);

    // Copy old data
    for (int r = 0; r < height_; ++r) {
        for (int c = 0; c < width_; ++c) {
            int new_r = r - new_origin_row;
            int new_c = c - new_origin_col;
            if (new_c >= 0 && new_c < new_width && new_r >= 0 && new_r < new_height) {
                int old_idx = get_index(c, r);
                int new_idx = new_r * new_width + new_c;
                new_data[new_idx] = data_[old_idx];
                new_weights[new_idx] = weights_[old_idx];
            }
        }
    }

    data_ = std::move(new_data);
    weights_ = std::move(new_weights);
    origin_x_ += new_origin_col * resolution_;
    origin_y_ += new_origin_row * resolution_;
    width_ = new_width;
    height_ = new_height;
}

void SdfMap::update(const sensor_msgs::msg::LaserScan& scan, const Eigen::Vector3f& pose) {
    float px = pose.x();
    float py = pose.y();
    float ptheta = pose.z();

    // Determine bounds for resizing
    float max_range = scan.range_max;
    resize_if_needed(px - max_range, py - max_range, px + max_range, py + max_range);

    // Inverse sensor model integration using ray casting
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
        float range = scan.ranges[i];
        if (std::isnan(range) || range < scan.range_min || range > scan.range_max) {
            continue;
        }

        float angle = ptheta + scan.angle_min + i * scan.angle_increment;
        float dir_x = std::cos(angle);
        float dir_y = std::sin(angle);

        // Raycast from sensor origin along the beam
        // We update cells along the ray up to range + trunc_dist
        float max_dist = range + trunc_dist_;
        
        // Simple step-based ray traversal (could use Bresenham or DDA for exact grid traversal)
        float step_size = resolution_ * 0.5f;
        for (float dist = 0.0f; dist <= max_dist; dist += step_size) {
            float wx = px + dist * dir_x;
            float wy = py + dist * dir_y;

            int col, row;
            utils::world_to_grid(wx, wy, origin_x_, origin_y_, resolution_, col, row);

            if (!is_valid(col, row)) continue;

            int idx = get_index(col, row);
            
            // TSDF calculation
            float sdf_val = range - dist;
            if (sdf_val < -trunc_dist_) {
                continue; // Behind the surface, outside truncation zone
            }
            if (sdf_val > trunc_dist_) {
                sdf_val = trunc_dist_; // Empty space truncated
            }

            // Weighted average
            float old_weight = weights_[idx];
            float old_sdf = data_[idx];
            float new_weight = 1.0f; // Simple uniform weight per hit
            
            weights_[idx] = old_weight + new_weight;
            data_[idx] = (old_weight * old_sdf + new_weight * sdf_val) / weights_[idx];
        }
    }
}

float SdfMap::get_distance(float x, float y) const {
    int col0, row0;
    utils::world_to_grid(x, y, origin_x_, origin_y_, resolution_, col0, row0);

    // Check if out of bounds (return truncation distance meaning unmapped/free)
    if (!is_valid(col0, row0) || !is_valid(col0 + 1, row0 + 1)) {
        return trunc_dist_;
    }

    // Bilinear interpolation
    float cx, cy;
    utils::grid_to_world(col0, row0, origin_x_, origin_y_, resolution_, cx, cy);
    
    float fx = (x - cx) / resolution_;
    float fy = (y - cy) / resolution_;

    float v00 = data_[get_index(col0, row0)];
    float v10 = data_[get_index(col0 + 1, row0)];
    float v01 = data_[get_index(col0, row0 + 1)];
    float v11 = data_[get_index(col0 + 1, row0 + 1)];

    return utils::bilinear_interpolate(fx, fy, v00, v10, v01, v11);
}

Eigen::Vector2f SdfMap::get_gradient(float x, float y) const {
    float dx = (get_distance(x + resolution_, y) - get_distance(x - resolution_, y)) / (2.0f * resolution_);
    float dy = (get_distance(x, y + resolution_) - get_distance(x, y - resolution_)) / (2.0f * resolution_);
    return Eigen::Vector2f(dx, dy);
}

std::vector<float> SdfMap::to_flat_array() const {
    return data_;
}

bool SdfMap::export_pgm(const std::string& path) const {
    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) return false;

    out << "P5\n" << width_ << " " << height_ << "\n255\n";

    for (int r = height_ - 1; r >= 0; --r) { // PGM origin is top-left, ours is bottom-left
        for (int c = 0; c < width_; ++c) {
            float dist = data_[get_index(c, r)];
            // Map [-trunc, trunc] to [0, 255]
            // Free space (dist > 0) will be lighter, occupied (dist < 0) darker
            int pixel_val = static_cast<int>((dist / trunc_dist_ * 127.0f) + 128.0f);
            pixel_val = std::max(0, std::min(255, pixel_val));
            out.put(static_cast<char>(pixel_val));
        }
    }
    return true;
}

} // namespace sdf_slam
