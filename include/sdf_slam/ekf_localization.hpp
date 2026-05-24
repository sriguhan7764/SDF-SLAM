#pragma once

#include <Eigen/Dense>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "sdf_slam/sdf_map.hpp"

namespace sdf_slam {

class EkfLocalization {
public:
    EkfLocalization();

    /**
     * @brief Initialize the EKF state and covariance.
     */
    void initialize(const Eigen::VectorXf& x0, const Eigen::MatrixXf& P0,
                    const Eigen::MatrixXf& Q, float R_lidar, const Eigen::MatrixXf& R_odom);

    /**
     * @brief Predict step using IMU angular velocity and assuming constant linear velocity.
     * @param imu_msg IMU data
     * @param dt Time step
     */
    void predict(const sensor_msgs::msg::Imu& imu_msg, float dt);

    /**
     * @brief Update step using LiDAR scan matched against the SDF map.
     * Uses ray casting to compute expected scan and numerical Jacobian.
     */
    void update_lidar(const sensor_msgs::msg::LaserScan& scan_msg, const SdfMap& map);

    /**
     * @brief Update step using Odometry velocity measurements.
     */
    void update_odometry(const nav_msgs::msg::Odometry& odom_msg);

    // Provide a tight LiDAR update using ICP result
    void update_icp(const Eigen::Vector3f& transform, float fitness);

    Eigen::Vector3f get_pose() const;
    Eigen::MatrixXf get_covariance() const;
    bool is_diverged() const;

private:
    // State: [x, y, theta, vx, vy, omega]^T
    Eigen::VectorXf x_;
    Eigen::MatrixXf P_;
    
    // Noise matrices
    Eigen::MatrixXf Q_;
    float R_lidar_;
    Eigen::MatrixXf R_odom_;
    
    bool initialized_;
    float divergence_threshold_;
};

} // namespace sdf_slam
