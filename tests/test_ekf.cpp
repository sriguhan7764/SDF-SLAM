#include <gtest/gtest.h>
#include "sdf_slam/ekf_localization.hpp"

TEST(EkfTest, Initialization) {
    sdf_slam::EkfLocalization ekf;
    
    Eigen::VectorXf x0 = Eigen::VectorXf::Zero(6);
    Eigen::MatrixXf P0 = Eigen::MatrixXf::Identity(6, 6);
    Eigen::MatrixXf Q = Eigen::MatrixXf::Identity(6, 6) * 0.1;
    Eigen::MatrixXf R_odom = Eigen::MatrixXf::Identity(3, 3) * 0.1;
    
    ekf.initialize(x0, P0, Q, 0.05f, R_odom);
    
    Eigen::Vector3f pose = ekf.get_pose();
    EXPECT_FLOAT_EQ(pose.x(), 0.0f);
    EXPECT_FLOAT_EQ(pose.y(), 0.0f);
    EXPECT_FLOAT_EQ(pose.z(), 0.0f);
}

TEST(EkfTest, PredictIncreasesUncertainty) {
    sdf_slam::EkfLocalization ekf;
    
    Eigen::VectorXf x0 = Eigen::VectorXf::Zero(6);
    Eigen::MatrixXf P0 = Eigen::MatrixXf::Identity(6, 6) * 0.01;
    Eigen::MatrixXf Q = Eigen::MatrixXf::Identity(6, 6) * 0.1;
    Eigen::MatrixXf R_odom = Eigen::MatrixXf::Identity(3, 3) * 0.1;
    
    ekf.initialize(x0, P0, Q, 0.05f, R_odom);
    
    sensor_msgs::msg::Imu imu;
    imu.angular_velocity.z = 0.1;
    
    ekf.predict(imu, 1.0f);
    
    Eigen::MatrixXf P1 = ekf.get_covariance();
    EXPECT_GT(P1.trace(), P0.trace());
}

TEST(EkfTest, UpdateReducesUncertainty) {
    sdf_slam::EkfLocalization ekf;
    
    Eigen::VectorXf x0 = Eigen::VectorXf::Zero(6);
    Eigen::MatrixXf P0 = Eigen::MatrixXf::Identity(6, 6) * 1.0;
    Eigen::MatrixXf Q = Eigen::MatrixXf::Identity(6, 6) * 0.1;
    Eigen::MatrixXf R_odom = Eigen::MatrixXf::Identity(3, 3) * 0.1;
    
    ekf.initialize(x0, P0, Q, 0.05f, R_odom);
    
    nav_msgs::msg::Odometry odom;
    odom.twist.twist.linear.x = 1.0;
    
    ekf.update_odometry(odom);
    
    Eigen::MatrixXf P1 = ekf.get_covariance();
    EXPECT_LT(P1.trace(), P0.trace());
}

TEST(EkfTest, DivergenceDetection) {
    sdf_slam::EkfLocalization ekf;
    
    Eigen::VectorXf x0 = Eigen::VectorXf::Zero(6);
    Eigen::MatrixXf P0 = Eigen::MatrixXf::Identity(6, 6) * 100.0; // High uncertainty
    Eigen::MatrixXf Q = Eigen::MatrixXf::Identity(6, 6) * 0.1;
    Eigen::MatrixXf R_odom = Eigen::MatrixXf::Identity(3, 3) * 0.1;
    
    ekf.initialize(x0, P0, Q, 0.05f, R_odom);
    
    EXPECT_TRUE(ekf.is_diverged());
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
