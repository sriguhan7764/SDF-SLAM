#pragma once

#include <vector>
#include <map>
#include <Eigen/Dense>

namespace sdf_slam {

struct PoseNode {
    int id;
    Eigen::Vector3f pose; // [x, y, theta]
};

struct Edge {
    int id_from;
    int id_to;
    Eigen::Vector3f transform; // relative transform [dx, dy, dtheta]
    Eigen::Matrix3f information; // inverse covariance
};

class PoseGraph {
public:
    PoseGraph();

    void add_node(const PoseNode& node);
    void add_edge(const Edge& edge);

    /**
     * @brief Optimize the pose graph using Gauss-Newton.
     * @param max_iterations Maximum number of iterations
     * @return true if converged
     */
    bool optimize(int max_iterations = 10);

    const std::map<int, PoseNode>& get_nodes() const { return nodes_; }
    const std::vector<Edge>& get_edges() const { return edges_; }
    
    int get_size() const { return nodes_.size(); }

private:
    std::map<int, PoseNode> nodes_;
    std::vector<Edge> edges_;
};

} // namespace sdf_slam
