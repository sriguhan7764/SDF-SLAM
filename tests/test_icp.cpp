#include <gtest/gtest.h>
#include "sdf_slam/icp_matcher.hpp"
#include "sdf_slam/sdf_map.hpp"

TEST(IcpTest, Convergence) {
    sdf_slam::SdfMap map(0.05f, 100, 100, 0.5f);
    
    // Create a synthetic wall at x = 2.0
    for (int y = -20; y <= 20; ++y) {
        sensor_msgs::msg::LaserScan scan;
        scan.angle_min = 0.0;
        scan.angle_max = 0.0;
        scan.angle_increment = 0.1;
        scan.range_min = 0.1;
        scan.range_max = 10.0;
        scan.ranges.push_back(2.0f);
        
        Eigen::Vector3f pose(0.0f, y * 0.05f, 0.0f);
        map.update(scan, pose);
    }
    
    sdf_slam::IcpMatcher icp(50, 1e-4, 0.5);
    
    // Create a scan observing the wall from a slightly offset pose
    sensor_msgs::msg::LaserScan scan;
    scan.angle_min = -0.5;
    scan.angle_max = 0.5;
    scan.angle_increment = 0.1;
    scan.range_min = 0.1;
    scan.range_max = 10.0;
    
    for (float a = scan.angle_min; a <= scan.angle_max; a += scan.angle_increment) {
        // Distance to wall at x=2 from pose x=0.2
        float dist = (2.0f - 0.2f) / std::cos(a);
        scan.ranges.push_back(dist);
    }
    
    // Initial guess is at origin (off by 0.2 in x)
    Eigen::Vector3f initial_pose(0.0f, 0.0f, 0.0f);
    
    sdf_slam::ICPResult result = icp.match(scan, initial_pose, map);
    
    EXPECT_TRUE(result.converged);
    
    // The transform should shift the pose by approximately +0.2 in x to align with the map
    EXPECT_NEAR(result.transform.x(), 0.2f, 0.05f);
    EXPECT_NEAR(result.transform.y(), 0.0f, 0.05f);
    EXPECT_NEAR(result.transform.z(), 0.0f, 0.05f);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
