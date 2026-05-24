#include "sdf_slam/loop_detector.hpp"
#include <cmath>
#include <algorithm>
#include <numeric>

namespace sdf_slam {

LoopDetector::LoopDetector(float similarity_threshold, float min_time_diff)
    : similarity_threshold_(similarity_threshold), min_time_diff_(min_time_diff) {}

std::vector<float> LoopDetector::encode_scan(const sensor_msgs::msg::LaserScan& scan) {
    // A simplified 1D Scan Context: binning ranges into angular sectors.
    // For 2D, we divide 360 degrees into N sectors and take the max range in each.
    const int num_sectors = 60; // 6 degrees per sector
    std::vector<float> descriptor(num_sectors, 0.0f);

    for (size_t i = 0; i < scan.ranges.size(); ++i) {
        float r = scan.ranges[i];
        if (std::isnan(r) || r < scan.range_min || r > scan.range_max) continue;

        float angle = scan.angle_min + i * scan.angle_increment;
        // Normalize angle to [0, 2pi)
        while (angle < 0) angle += 2.0 * M_PI;
        while (angle >= 2.0 * M_PI) angle -= 2.0 * M_PI;

        int sector = static_cast<int>((angle / (2.0 * M_PI)) * num_sectors);
        sector = std::max(0, std::min(num_sectors - 1, sector));

        descriptor[sector] = std::max(descriptor[sector], r);
    }

    // Normalize descriptor (L2 norm)
    float sq_sum = 0.0f;
    for (float v : descriptor) sq_sum += v * v;
    float norm = std::sqrt(sq_sum);
    
    if (norm > 1e-6f) {
        for (float& v : descriptor) v /= norm;
    }

    return descriptor;
}

float LoopDetector::compute_similarity(const std::vector<float>& d1, const std::vector<float>& d2) const {
    if (d1.size() != d2.size()) return 0.0f;
    
    float dot = 0.0f;
    for (size_t i = 0; i < d1.size(); ++i) {
        dot += d1[i] * d2[i];
    }
    return dot;
}

LoopConstraint LoopDetector::detect(const sensor_msgs::msg::LaserScan& scan, int node_id, double timestamp) {
    std::vector<float> descriptor = encode_scan(scan);
    
    LoopConstraint best_match;
    best_match.query_id = -1;
    best_match.match_id = -1;
    best_match.similarity = 0.0f;

    for (const auto& node : database_) {
        // Enforce minimum time difference
        if (timestamp - node.timestamp < min_time_diff_) continue;

        // In 2D, we should also handle rotational invariance (shifting the descriptor).
        // For simplicity, we just do a direct comparison here (assumes similar orientation).
        // A full implementation would circular-shift `d2` to find max similarity.
        float max_sim = 0.0f;
        
        // Circular shift matching
        for (size_t shift = 0; shift < descriptor.size(); ++shift) {
            std::vector<float> shifted(descriptor.size());
            for (size_t i = 0; i < descriptor.size(); ++i) {
                shifted[i] = descriptor[(i + shift) % descriptor.size()];
            }
            float sim = compute_similarity(shifted, node.descriptor);
            if (sim > max_sim) max_sim = sim;
        }

        if (max_sim > best_match.similarity) {
            best_match.similarity = max_sim;
            best_match.match_id = node.id;
        }
    }

    // Add to database
    database_.push_back({node_id, timestamp, descriptor});

    if (best_match.similarity > similarity_threshold_) {
        best_match.query_id = node_id;
        return best_match;
    }

    best_match.query_id = -1;
    return best_match;
}

} // namespace sdf_slam
