#include "sdf_slam/pose_graph.hpp"
#include "sdf_slam/sdf_utils.hpp"
#include <iostream>

namespace sdf_slam {

PoseGraph::PoseGraph() {}

void PoseGraph::add_node(const PoseNode& node) {
    nodes_[node.id] = node;
}

void PoseGraph::add_edge(const Edge& edge) {
    edges_.push_back(edge);
}

bool PoseGraph::optimize(int max_iterations) {
    if (nodes_.empty() || edges_.empty()) return true;

    int n_nodes = nodes_.size();
    
    // Create a mapping from node ID to index
    std::map<int, int> id_to_idx;
    int idx = 0;
    for (const auto& pair : nodes_) {
        id_to_idx[pair.first] = idx++;
    }

    for (int iter = 0; iter < max_iterations; ++iter) {
        Eigen::MatrixXf H = Eigen::MatrixXf::Zero(n_nodes * 3, n_nodes * 3);
        Eigen::VectorXf b = Eigen::VectorXf::Zero(n_nodes * 3);
        
        float total_error = 0.0f;

        for (const auto& edge : edges_) {
            int i = id_to_idx[edge.id_from];
            int j = id_to_idx[edge.id_to];

            Eigen::Vector3f xi = nodes_[edge.id_from].pose;
            Eigen::Vector3f xj = nodes_[edge.id_to].pose;
            Eigen::Vector3f z = edge.transform;

            float ci = std::cos(xi.z());
            float si = std::sin(xi.z());
            
            Eigen::Matrix2f Ri_T;
            Ri_T << ci, si,
                   -si, ci;

            Eigen::Vector2f diff(xj.x() - xi.x(), xj.y() - xi.y());
            Eigen::Vector2f local_diff = Ri_T * diff;
            
            Eigen::Vector3f e;
            e.head<2>() = local_diff - z.head<2>();
            e.z() = utils::normalize_angle(xj.z() - xi.z() - z.z());

            total_error += e.transpose() * edge.information * e;

            // Jacobians
            Eigen::Matrix3f A = Eigen::Matrix3f::Zero(); // wrt xi
            A(0, 0) = -ci; A(0, 1) = -si; A(0, 2) = -si * diff.x() + ci * diff.y();
            A(1, 0) =  si; A(1, 1) = -ci; A(1, 2) = -ci * diff.x() - si * diff.y();
            A(2, 2) = -1.0f;

            Eigen::Matrix3f B = Eigen::Matrix3f::Zero(); // wrt xj
            B(0, 0) =  ci; B(0, 1) =  si;
            B(1, 0) = -si; B(1, 1) =  ci;
            B(2, 2) =  1.0f;

            Eigen::Matrix3f H_ii = A.transpose() * edge.information * A;
            Eigen::Matrix3f H_ij = A.transpose() * edge.information * B;
            Eigen::Matrix3f H_jj = B.transpose() * edge.information * B;

            Eigen::Vector3f b_i = -A.transpose() * edge.information * e;
            Eigen::Vector3f b_j = -B.transpose() * edge.information * e;

            H.block<3, 3>(i * 3, i * 3) += H_ii;
            H.block<3, 3>(i * 3, j * 3) += H_ij;
            H.block<3, 3>(j * 3, i * 3) += H_ij.transpose();
            H.block<3, 3>(j * 3, j * 3) += H_jj;

            b.segment<3>(i * 3) += b_i;
            b.segment<3>(j * 3) += b_j;
        }

        // Anchor the first node to avoid gauge freedom
        H.block<3, 3>(0, 0) += Eigen::Matrix3f::Identity() * 1e6;

        Eigen::VectorXf dx = H.ldlt().solve(b);

        // Update nodes
        float max_dx = 0.0f;
        for (auto& pair : nodes_) {
            int i = id_to_idx[pair.first];
            Eigen::Vector3f step = dx.segment<3>(i * 3);
            pair.second.pose += step;
            pair.second.pose.z() = utils::normalize_angle(pair.second.pose.z());
            
            max_dx = std::max(max_dx, step.norm());
        }

        if (max_dx < 1e-4) {
            return true; // Converged
        }
    }

    return false;
}

} // namespace sdf_slam
