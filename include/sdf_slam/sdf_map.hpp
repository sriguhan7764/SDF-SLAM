#pragma once

#include <vector>
#include <string>
#include <Eigen/Dense>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

namespace sdf_slam {

class SdfMap {
public:
    SdfMap(float resolution, int initial_width, int initial_height, float trunc_dist);

    // Integrate a new LiDAR scan given the sensor pose (x, y, theta)
    void update(const sensor_msgs::msg::LaserScan& scan, const Eigen::Vector3f& pose);

    // Get the SDF value at a world coordinate. Returns truncation distance if out of bounds.
    float get_distance(float x, float y) const;

    // Get the gradient (dx, dy) of the SDF at a world coordinate.
    Eigen::Vector2f get_gradient(float x, float y) const;

    // Export map to a PGM file for visualization
    bool export_pgm(const std::string& path) const;

    // Export to flat array format for ROS message
    std::vector<float> to_flat_array() const;

    // Getters
    float get_resolution() const { return resolution_; }
    float get_origin_x() const { return origin_x_; }
    float get_origin_y() const { return origin_y_; }
    int get_width() const { return width_; }
    int get_height() const { return height_; }
    float get_trunc_dist() const { return trunc_dist_; }

private:
    void resize_if_needed(float min_x, float min_y, float max_x, float max_y);
    int get_index(int col, int row) const;
    bool is_valid(int col, int row) const;

    float resolution_;
    float origin_x_;
    float origin_y_;
    int width_;
    int height_;
    float trunc_dist_;

    // 1D flat array for cache-friendly row-major access
    std::vector<float> data_;
    std::vector<float> weights_; // Used for running average TSDF integration
};

} // namespace sdf_slam
