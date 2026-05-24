#include "sdf_slam/ekf_localization.hpp"
#include "sdf_slam/ray_caster.hpp"
#include "sdf_slam/sdf_utils.hpp"
#include <iostream>

namespace sdf_slam {

EkfLocalization::EkfLocalization() : initialized_(false), divergence_threshold_(10.0f) {
    x_ = Eigen::VectorXf::Zero(6);
    P_ = Eigen::MatrixXf::Identity(6, 6);
}

void EkfLocalization::initialize(const Eigen::VectorXf& x0, const Eigen::MatrixXf& P0,
                                 const Eigen::MatrixXf& Q, float R_lidar, const Eigen::MatrixXf& R_odom) {
    x_ = x0;
    P_ = P0;
    Q_ = Q;
    R_lidar_ = R_lidar;
    R_odom_ = R_odom;
    initialized_ = true;
}

void EkfLocalization::predict(const sensor_msgs::msg::Imu& imu_msg, float dt) {
    if (!initialized_) return;

    // Use IMU z-axis angular velocity
    float omega = imu_msg.angular_velocity.z;
    x_(5) = omega;

    float theta = x_(2);
    float vx = x_(3);
    float vy = x_(4);

    // Motion model (constant velocity assumption for linear)
    // x_k = x_{k-1} + (vx * cos(theta) - vy * sin(theta)) * dt
    // y_k = y_{k-1} + (vx * sin(theta) + vy * cos(theta)) * dt
    // theta_k = theta_{k-1} + omega * dt
    
    float c_th = std::cos(theta);
    float s_th = std::sin(theta);

    x_(0) += (vx * c_th - vy * s_th) * dt;
    x_(1) += (vx * s_th + vy * c_th) * dt;
    x_(2) = utils::normalize_angle(x_(2) + omega * dt);

    // Jacobian F
    Eigen::MatrixXf F = Eigen::MatrixXf::Identity(6, 6);
    F(0, 2) = (-vx * s_th - vy * c_th) * dt;
    F(0, 3) = c_th * dt;
    F(0, 4) = -s_th * dt;
    
    F(1, 2) = (vx * c_th - vy * s_th) * dt;
    F(1, 3) = s_th * dt;
    F(1, 4) = c_th * dt;
    
    F(2, 5) = dt;

    // Covariance update
    P_ = F * P_ * F.transpose() + Q_;
}

void EkfLocalization::update_lidar(const sensor_msgs::msg::LaserScan& scan_msg, const SdfMap& map) {
    if (!initialized_) return;

    RayCaster caster(map);
    Eigen::Vector3f pose = get_pose();

    // To avoid massive matrices, we can subsample the scan or process it in batches
    int step = 10;
    int num_measurements = scan_msg.ranges.size() / step;
    if (num_measurements == 0) return;

    Eigen::VectorXf z(num_measurements);
    Eigen::VectorXf z_hat(num_measurements);
    Eigen::MatrixXf H(num_measurements, 6);
    H.setZero();

    float delta = 1e-4; // Perturbation for numerical Jacobian
    Eigen::Vector3f pose_plus_x = pose + Eigen::Vector3f(delta, 0, 0);
    Eigen::Vector3f pose_plus_y = pose + Eigen::Vector3f(0, delta, 0);
    Eigen::Vector3f pose_plus_th = pose + Eigen::Vector3f(0, 0, delta);

    int valid_meas = 0;
    for (size_t i = 0; i < scan_msg.ranges.size(); i += step) {
        float r = scan_msg.ranges[i];
        if (std::isnan(r) || r < scan_msg.range_min || r > scan_msg.range_max) {
            continue;
        }

        float angle = scan_msg.angle_min + i * scan_msg.angle_increment;
        
        // Expected measurement
        float r_hat = caster.cast_ray(pose, angle, scan_msg.range_max);
        
        // If the expected ray doesn't hit anything but the real one did, it's a bad match
        if (r_hat >= scan_msg.range_max - 0.1f) continue;

        z(valid_meas) = r;
        z_hat(valid_meas) = r_hat;

        // Numerical Jacobian for [x, y, theta]
        float r_hat_x = caster.cast_ray(pose_plus_x, angle, scan_msg.range_max);
        float r_hat_y = caster.cast_ray(pose_plus_y, angle, scan_msg.range_max);
        float r_hat_th = caster.cast_ray(pose_plus_th, angle, scan_msg.range_max);

        H(valid_meas, 0) = (r_hat_x - r_hat) / delta;
        H(valid_meas, 1) = (r_hat_y - r_hat) / delta;
        H(valid_meas, 2) = (r_hat_th - r_hat) / delta;
        
        valid_meas++;
    }

    if (valid_meas < 5) return; // Not enough constraints

    z.conservativeResize(valid_meas);
    z_hat.conservativeResize(valid_meas);
    H.conservativeResize(valid_meas, 6);

    Eigen::VectorXf y = z - z_hat; // Innovation
    Eigen::MatrixXf R = Eigen::MatrixXf::Identity(valid_meas, valid_meas) * R_lidar_;
    
    Eigen::MatrixXf S = H * P_ * H.transpose() + R;
    Eigen::MatrixXf K = P_ * H.transpose() * S.inverse();

    x_ = x_ + K * y;
    x_(2) = utils::normalize_angle(x_(2));
    
    Eigen::MatrixXf I = Eigen::MatrixXf::Identity(6, 6);
    P_ = (I - K * H) * P_;
}

void EkfLocalization::update_icp(const Eigen::Vector3f& transform, float fitness) {
    if (!initialized_) return;
    
    // Pseudo-measurement of pose change
    Eigen::VectorXf z(3);
    z << x_(0) + transform.x(), x_(1) + transform.y(), utils::normalize_angle(x_(2) + transform.z());
    
    Eigen::VectorXf z_hat = x_.head(3);
    
    Eigen::MatrixXf H = Eigen::MatrixXf::Zero(3, 6);
    H.block<3, 3>(0, 0) = Eigen::Matrix3f::Identity();
    
    Eigen::VectorXf y = z - z_hat;
    y(2) = utils::normalize_angle(y(2));
    
    // Adaptive noise based on ICP fitness
    Eigen::Matrix3f R = Eigen::Matrix3f::Identity() * (R_lidar_ + fitness);
    
    Eigen::MatrixXf S = H * P_ * H.transpose() + R;
    Eigen::MatrixXf K = P_ * H.transpose() * S.inverse();

    x_ = x_ + K * y;
    x_(2) = utils::normalize_angle(x_(2));
    
    Eigen::MatrixXf I = Eigen::MatrixXf::Identity(6, 6);
    P_ = (I - K * H) * P_;
}

void EkfLocalization::update_odometry(const nav_msgs::msg::Odometry& odom_msg) {
    if (!initialized_) return;

    // Measurement is local linear velocity vx, vy and angular velocity omega
    Eigen::VectorXf z(3);
    z << odom_msg.twist.twist.linear.x, odom_msg.twist.twist.linear.y, odom_msg.twist.twist.angular.z;

    Eigen::VectorXf z_hat(3);
    z_hat << x_(3), x_(4), x_(5);

    Eigen::MatrixXf H = Eigen::MatrixXf::Zero(3, 6);
    H.block<3, 3>(0, 3) = Eigen::Matrix3f::Identity();

    Eigen::VectorXf y = z - z_hat;
    
    Eigen::MatrixXf S = H * P_ * H.transpose() + R_odom_;
    Eigen::MatrixXf K = P_ * H.transpose() * S.inverse();

    x_ = x_ + K * y;
    x_(2) = utils::normalize_angle(x_(2));
    
    Eigen::MatrixXf I = Eigen::MatrixXf::Identity(6, 6);
    P_ = (I - K * H) * P_;
}

Eigen::Vector3f EkfLocalization::get_pose() const {
    return Eigen::Vector3f(x_(0), x_(1), x_(2));
}

Eigen::MatrixXf EkfLocalization::get_covariance() const {
    return P_;
}

bool EkfLocalization::is_diverged() const {
    // Check trace of position covariance
    return (P_(0, 0) + P_(1, 1)) > divergence_threshold_;
}

} // namespace sdf_slam
