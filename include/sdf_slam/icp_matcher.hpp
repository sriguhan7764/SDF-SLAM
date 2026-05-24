#pragma once

#include "sdf_slam/sdf_map.hpp"
#include <sensor_msgs/msg/laser_scan.hpp>
#include <Eigen/Dense>

namespace sdf_slam {

struct ICPResult {
    Eigen::Vector3f transform; // [dx, dy, dtheta] relative to initial guess
    float fitness; // Mean squared error of inliers
    bool converged;
    int iterations;
};

class IcpMatcher {
public:
    IcpMatcher(int max_iterations, float tolerance, float max_dist);

    /**
     * @brief Match a scan against the SDF map using point-to-line ICP.
     * @param scan The incoming LiDAR scan
     * @param initial_pose The initial guess of the sensor pose [x, y, theta]
     * @param map The current SDF map
     * @return ICPResult containing the relative transform and fitness
     */
    ICPResult match(const sensor_msgs::msg::LaserScan& scan, 
                    const Eigen::Vector3f& initial_pose, 
                    const SdfMap& map);

private:
    int max_iterations_;
    float tolerance_;
    float max_dist_;
};

} // namespace sdf_slam
