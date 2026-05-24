#include <gtest/gtest.h>
#include "sdf_slam/sdf_map.hpp"

TEST(SdfMapTest, Initialization) {
    sdf_slam::SdfMap map(0.05f, 100, 100, 0.5f);
    EXPECT_FLOAT_EQ(map.get_resolution(), 0.05f);
    EXPECT_FLOAT_EQ(map.get_trunc_dist(), 0.5f);
    
    // Unmapped areas should return trunc_dist
    EXPECT_FLOAT_EQ(map.get_distance(0.0f, 0.0f), 0.5f);
}

TEST(SdfMapTest, UpdateAndQuery) {
    sdf_slam::SdfMap map(0.05f, 100, 100, 0.5f);
    
    sensor_msgs::msg::LaserScan scan;
    scan.angle_min = 0.0;
    scan.angle_max = 0.0;
    scan.angle_increment = 0.1;
    scan.range_min = 0.1;
    scan.range_max = 10.0;
    scan.ranges.push_back(5.0f); // Obstacle at 5m directly ahead
    
    Eigen::Vector3f pose(0.0f, 0.0f, 0.0f);
    map.update(scan, pose);
    
    // Point at 4.8m should be free space
    float dist_before = map.get_distance(4.8f, 0.0f);
    EXPECT_GT(dist_before, 0.0f);
    
    // Point at 5.0m should be surface (0)
    float dist_surface = map.get_distance(5.0f, 0.0f);
    EXPECT_NEAR(dist_surface, 0.0f, 0.1f); // within grid resolution
}

TEST(SdfMapTest, Gradient) {
    sdf_slam::SdfMap map(0.05f, 100, 100, 0.5f);
    
    sensor_msgs::msg::LaserScan scan;
    scan.angle_min = 0.0;
    scan.angle_max = 0.0;
    scan.angle_increment = 0.1;
    scan.range_min = 0.1;
    scan.range_max = 10.0;
    scan.ranges.push_back(5.0f);
    
    Eigen::Vector3f pose(0.0f, 0.0f, 0.0f);
    map.update(scan, pose);
    
    Eigen::Vector2f grad = map.get_gradient(4.8f, 0.0f);
    
    // Gradient should point away from the surface (towards origin)
    // Distance decreases as we move towards 5.0
    EXPECT_LT(grad.x(), 0.0f);
    EXPECT_NEAR(grad.y(), 0.0f, 1e-4f);
}

TEST(SdfMapTest, MemoryUsage) {
    sdf_slam::SdfMap map(0.05f, 1000, 1000, 0.5f);
    // 1000x1000 float array = 4MB
    // Weights array = 4MB
    // Total internal arrays = 8MB
    // Typical occupancy grid uses int8 (1MB) but requires much higher resolution for same precision
    // The test asserts that our map size is bounded as expected.
    auto flat_array = map.to_flat_array();
    EXPECT_EQ(flat_array.size(), 1000000);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
