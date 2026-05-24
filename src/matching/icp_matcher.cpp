#include "sdf_slam/icp_matcher.hpp"
#include <vector>
#include <cmath>
#include <iostream>

namespace sdf_slam {

IcpMatcher::IcpMatcher(int max_iterations, float tolerance, float max_dist)
    : max_iterations_(max_iterations), tolerance_(tolerance), max_dist_(max_dist) {}

ICPResult IcpMatcher::match(const sensor_msgs::msg::LaserScan& scan, 
                            const Eigen::Vector3f& initial_pose, 
                            const SdfMap& map) {
    ICPResult result;
    result.converged = false;
    result.iterations = 0;
    result.transform = Eigen::Vector3f::Zero(); // Transform relative to initial_pose

    Eigen::Vector3f current_pose = initial_pose;

    // Convert scan to local points
    std::vector<Eigen::Vector2f> local_points;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
        float r = scan.ranges[i];
        if (std::isnan(r) || r < scan.range_min || r > scan.range_max) continue;
        
        float a = scan.angle_min + i * scan.angle_increment;
        local_points.emplace_back(r * std::cos(a), r * std::sin(a));
    }

    if (local_points.empty()) {
        result.fitness = -1.0f;
        return result;
    }

    float prev_error = 1e9;

    for (int iter = 0; iter < max_iterations_; ++iter) {
        result.iterations++;
        
        float c_th = std::cos(current_pose.z());
        float s_th = std::sin(current_pose.z());
        Eigen::Matrix2f R;
        R << c_th, -s_th,
             s_th,  c_th;
        Eigen::Vector2f t(current_pose.x(), current_pose.y());

        // Gauss-Newton matrices
        Eigen::Matrix3f H = Eigen::Matrix3f::Zero();
        Eigen::Vector3f b = Eigen::Vector3f::Zero();
        
        float total_error = 0.0f;
        int inliers = 0;

        for (const auto& p_local : local_points) {
            Eigen::Vector2f p_world = R * p_local + t;
            
            // Point-to-line using SDF
            float dist = map.get_distance(p_world.x(), p_world.y());
            
            // Ignore points too far from any surface
            if (std::abs(dist) > max_dist_) continue;
            
            // Get gradient (normal) at this point
            Eigen::Vector2f n = map.get_gradient(p_world.x(), p_world.y());
            if (n.norm() < 1e-6) continue;
            n.normalize();

            // Jacobian of the error e = n^T * (R*p + t) 
            // wrt delta = [dx, dy, dtheta]
            float jac_theta = n.x() * (-s_th * p_local.x() - c_th * p_local.y()) + 
                              n.y() * ( c_th * p_local.x() - s_th * p_local.y());
            
            Eigen::Vector3f J;
            J << n.x(), n.y(), jac_theta;

            H += J * J.transpose();
            b -= J * dist;
            
            total_error += dist * dist;
            inliers++;
        }

        if (inliers < 10) {
            break; // Not enough constraints
        }

        Eigen::Vector3f delta = H.ldlt().solve(b);
        current_pose += delta;
        current_pose.z() = std::atan2(std::sin(current_pose.z()), std::cos(current_pose.z()));

        float mean_error = total_error / inliers;
        
        // Convergence check
        if (delta.norm() < tolerance_ || std::abs(prev_error - mean_error) < tolerance_) {
            result.converged = true;
            result.fitness = mean_error;
            break;
        }
        
        prev_error = mean_error;
        result.fitness = mean_error;
    }

    // Transform is the difference from initial
    result.transform = current_pose - initial_pose;
    // Normalize angle difference
    result.transform.z() = std::atan2(std::sin(result.transform.z()), std::cos(result.transform.z()));

    return result;
}

} // namespace sdf_slam
