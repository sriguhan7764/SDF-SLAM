#pragma once

#include <vector>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <Eigen/Dense>

namespace sdf_slam {

struct LoopConstraint {
    int query_id;
    int match_id;
    float similarity;
};

class LoopDetector {
public:
    LoopDetector(float similarity_threshold = 0.90f, float min_time_diff = 30.0f);

    /**
     * @brief Encode a scan into a 1D descriptor (simplified ScanContext for 2D).
     */
    std::vector<float> encode_scan(const sensor_msgs::msg::LaserScan& scan);

    /**
     * @brief Add a new scan to the database and check for loop closures.
     * @param scan The current scan
     * @param node_id The ID of the current pose graph node
     * @param timestamp The timestamp of the scan in seconds
     * @return LoopConstraint if a loop is found, otherwise query_id = -1
     */
    LoopConstraint detect(const sensor_msgs::msg::LaserScan& scan, int node_id, double timestamp);

private:
    float similarity_threshold_;
    float min_time_diff_;
    
    struct NodeData {
        int id;
        double timestamp;
        std::vector<float> descriptor;
    };
    
    std::vector<NodeData> database_;

    // Computes cosine similarity
    float compute_similarity(const std::vector<float>& d1, const std::vector<float>& d2) const;
};

} // namespace sdf_slam
