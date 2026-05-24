#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "sdf_slam/sdf_map.hpp"
#include "sdf_slam/ekf_localization.hpp"
#include "sdf_slam/icp_matcher.hpp"
#include "sdf_slam/loop_detector.hpp"
#include "sdf_slam/pose_graph.hpp"
#include "sdf_slam/srv/save_map.hpp"
#include "sdf_slam/msg/sdf_map.hpp"

#include <memory>
#include <mutex>
#include <fstream>

using std::placeholders::_1;
using std::placeholders::_2;

class SlamNode : public rclcpp::Node {
public:
    SlamNode() : Node("slam_node"), node_count_(0) {
        // Parameters
        this->declare_parameter("map_resolution", 0.05);
        this->declare_parameter("map_initial_width", 1000);
        this->declare_parameter("map_initial_height", 1000);
        this->declare_parameter("truncation_distance", 0.5);

        this->declare_parameter("q_x", 0.01);
        this->declare_parameter("q_y", 0.01);
        this->declare_parameter("q_theta", 0.01);
        this->declare_parameter("q_vx", 0.05);
        this->declare_parameter("q_vy", 0.05);
        this->declare_parameter("q_omega", 0.05);

        this->declare_parameter("r_lidar_dist", 0.05);

        this->declare_parameter("r_odom_vx", 0.01);
        this->declare_parameter("r_odom_vy", 0.01);
        this->declare_parameter("r_odom_omega", 0.01);

        this->declare_parameter("icp_max_iterations", 50);
        this->declare_parameter("icp_tolerance", 1e-4);
        this->declare_parameter("icp_max_correspondence_dist", 0.5);

        this->declare_parameter("lc_similarity_threshold", 0.90);
        this->declare_parameter("lc_search_radius", 5.0);
        this->declare_parameter("lc_min_time_diff", 30.0);

        this->declare_parameter("pg_optimization_interval", 10);

        // Initialize components
        float res = this->get_parameter("map_resolution").as_double();
        int width = this->get_parameter("map_initial_width").as_int();
        int height = this->get_parameter("map_initial_height").as_int();
        float trunc_dist = this->get_parameter("truncation_distance").as_double();
        
        map_ = std::make_shared<sdf_slam::SdfMap>(res, width, height, trunc_dist);

        Eigen::VectorXf x0 = Eigen::VectorXf::Zero(6);
        Eigen::MatrixXf P0 = Eigen::MatrixXf::Identity(6, 6) * 1e-3;
        
        Eigen::MatrixXf Q = Eigen::MatrixXf::Zero(6, 6);
        Q(0,0) = this->get_parameter("q_x").as_double();
        Q(1,1) = this->get_parameter("q_y").as_double();
        Q(2,2) = this->get_parameter("q_theta").as_double();
        Q(3,3) = this->get_parameter("q_vx").as_double();
        Q(4,4) = this->get_parameter("q_vy").as_double();
        Q(5,5) = this->get_parameter("q_omega").as_double();

        float r_lidar = this->get_parameter("r_lidar_dist").as_double();

        Eigen::MatrixXf R_odom = Eigen::MatrixXf::Zero(3, 3);
        R_odom(0,0) = this->get_parameter("r_odom_vx").as_double();
        R_odom(1,1) = this->get_parameter("r_odom_vy").as_double();
        R_odom(2,2) = this->get_parameter("r_odom_omega").as_double();

        ekf_.initialize(x0, P0, Q, r_lidar, R_odom);

        icp_ = std::make_shared<sdf_slam::IcpMatcher>(
            this->get_parameter("icp_max_iterations").as_int(),
            this->get_parameter("icp_tolerance").as_double(),
            this->get_parameter("icp_max_correspondence_dist").as_double()
        );

        loop_detector_ = std::make_shared<sdf_slam::LoopDetector>(
            this->get_parameter("lc_similarity_threshold").as_double(),
            this->get_parameter("lc_min_time_diff").as_double()
        );

        pose_graph_ = std::make_shared<sdf_slam::PoseGraph>();

        // ROS Setup
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, std::bind(&SlamNode::scan_callback, this, _1));
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 10, std::bind(&SlamNode::imu_callback, this, _1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&SlamNode::odom_callback, this, _1));

        occ_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 1);
        sdf_map_pub_ = this->create_publisher<sdf_slam::msg::SdfMap>("/sdf_map", 1);
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/slam/pose", 10);
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/slam/path", 1);

        save_map_srv_ = this->create_service<sdf_slam::srv::SaveMap>(
            "map_save", std::bind(&SlamNode::save_map_callback, this, _1, _2));

        timer_ = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&SlamNode::timer_callback, this));
        
        last_imu_time_ = this->now();
        RCLCPP_INFO(this->get_logger(), "SDF-SLAM initialized.");
    }

private:
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        rclcpp::Time current_time(msg->header.stamp);
        double dt = (current_time - last_imu_time_).seconds();
        if (dt <= 0.0) return;
        last_imu_time_ = current_time;

        ekf_.predict(*msg, dt);
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        ekf_.update_odometry(*msg);
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        Eigen::Vector3f prior_pose = ekf_.get_pose();

        // 1. Scan Matching (ICP)
        sdf_slam::ICPResult icp_result = icp_->match(*msg, prior_pose, *map_);

        // 2. EKF Update
        if (icp_result.converged) {
            ekf_.update_icp(icp_result.transform, icp_result.fitness);
        } else {
            // Fallback to slower EKF LiDAR update
            ekf_.update_lidar(*msg, *map_);
        }

        Eigen::Vector3f current_pose = ekf_.get_pose();

        // 3. Map Update
        map_->update(*msg, current_pose);

        // 4. Loop Closure & Pose Graph
        double timestamp = rclcpp::Time(msg->header.stamp).seconds();
        sdf_slam::PoseNode node{node_count_, current_pose};
        pose_graph_->add_node(node);

        if (node_count_ > 0) {
            // Odometry edge from previous node
            sdf_slam::Edge odom_edge;
            odom_edge.id_from = node_count_ - 1;
            odom_edge.id_to = node_count_;
            
            // Transform in local frame of previous node
            Eigen::Vector3f prev_pose = pose_graph_->get_nodes().at(node_count_ - 1).pose;
            float c = std::cos(prev_pose.z());
            float s = std::sin(prev_pose.z());
            Eigen::Matrix2f R_prev_inv;
            R_prev_inv << c, s, -s, c;
            
            Eigen::Vector2f diff(current_pose.x() - prev_pose.x(), current_pose.y() - prev_pose.y());
            Eigen::Vector2f local_diff = R_prev_inv * diff;
            
            odom_edge.transform << local_diff.x(), local_diff.y(), sdf_slam::utils::normalize_angle(current_pose.z() - prev_pose.z());
            odom_edge.information = Eigen::Matrix3f::Identity() * 10.0f; // High confidence
            
            pose_graph_->add_edge(odom_edge);
        }

        sdf_slam::LoopConstraint loop = loop_detector_->detect(*msg, node_count_, timestamp);
        if (loop.query_id != -1) {
            RCLCPP_INFO(this->get_logger(), "Loop closure detected between %d and %d (sim: %.2f)", loop.query_id, loop.match_id, loop.similarity);
            
            // Add loop edge (in a real system, you'd run ICP between the two scans to get the exact transform)
            // For now, we use a weak constraint based on similarity
            sdf_slam::Edge loop_edge;
            loop_edge.id_from = loop.match_id;
            loop_edge.id_to = loop.query_id;
            loop_edge.transform = Eigen::Vector3f::Zero(); // Simplification
            loop_edge.information = Eigen::Matrix3f::Identity() * (loop.similarity * 2.0f);
            
            pose_graph_->add_edge(loop_edge);
            
            if (pose_graph_->optimize()) {
                RCLCPP_INFO(this->get_logger(), "Pose graph optimized.");
                // Update current EKF pose based on optimized graph
                Eigen::Vector3f optimized_pose = pose_graph_->get_nodes().at(node_count_).pose;
                // A full system would also rebuild the map here
                // ekf_.set_pose(optimized_pose);
            }
        } else if (node_count_ % this->get_parameter("pg_optimization_interval").as_int() == 0) {
            pose_graph_->optimize();
        }

        node_count_++;

        // Publish TF
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = msg->header.stamp;
        t.header.frame_id = "map";
        t.child_frame_id = "base_link";
        t.transform.translation.x = current_pose.x();
        t.transform.translation.y = current_pose.y();
        t.transform.translation.z = 0.0;
        
        tf2::Quaternion q;
        q.setRPY(0, 0, current_pose.z());
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();

        tf_broadcaster_->sendTransform(t);

        // Publish Pose
        geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
        pose_msg.header = t.header;
        pose_msg.pose.pose.position.x = current_pose.x();
        pose_msg.pose.pose.position.y = current_pose.y();
        pose_msg.pose.pose.orientation = t.transform.rotation;
        
        Eigen::MatrixXf cov = ekf_.get_covariance();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                // Map x, y, theta to pose covariance (which is 6x6)
                int r_idx = (i == 2) ? 5 : i;
                int c_idx = (j == 2) ? 5 : j;
                pose_msg.pose.covariance[r_idx * 6 + c_idx] = cov(i, j);
            }
        }
        pose_pub_->publish(pose_msg);
        
        // Add to path
        geometry_msgs::msg::PoseStamped ps;
        ps.header = t.header;
        ps.pose = pose_msg.pose.pose;
        path_msg_.header = t.header;
        path_msg_.poses.push_back(ps);
        path_pub_->publish(path_msg_);
    }

    void timer_callback() {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Publish SDF map
        sdf_slam::msg::SdfMap sdf_msg;
        sdf_msg.header.stamp = this->now();
        sdf_msg.header.frame_id = "map";
        sdf_msg.origin_x = map_->get_origin_x();
        sdf_msg.origin_y = map_->get_origin_y();
        sdf_msg.resolution = map_->get_resolution();
        sdf_msg.width = map_->get_width();
        sdf_msg.height = map_->get_height();
        sdf_msg.data = map_->to_flat_array();
        sdf_map_pub_->publish(sdf_msg);

        // Publish Occupancy Grid for RViz
        nav_msgs::msg::OccupancyGrid occ_msg;
        occ_msg.header = sdf_msg.header;
        occ_msg.info.resolution = map_->get_resolution();
        occ_msg.info.width = map_->get_width();
        occ_msg.info.height = map_->get_height();
        occ_msg.info.origin.position.x = map_->get_origin_x();
        occ_msg.info.origin.position.y = map_->get_origin_y();
        
        occ_msg.data.resize(map_->get_width() * map_->get_height());
        for (size_t i = 0; i < sdf_msg.data.size(); ++i) {
            float dist = sdf_msg.data[i];
            if (dist >= map_->get_trunc_dist() - 1e-4) {
                occ_msg.data[i] = -1; // Unknown
            } else if (dist <= 0.0f) {
                occ_msg.data[i] = 100; // Occupied
            } else {
                occ_msg.data[i] = 0; // Free
            }
        }
        occ_map_pub_->publish(occ_msg);
    }

    void save_map_callback(const std::shared_ptr<sdf_slam::srv::SaveMap::Request> request,
                           std::shared_ptr<sdf_slam::srv::SaveMap::Response> response) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        std::string pgm_path = request->filename + ".pgm";
        if (map_->export_pgm(pgm_path)) {
            // Also save metadata
            std::string meta_path = request->filename + ".yaml";
            std::ofstream meta(meta_path);
            meta << "resolution: " << map_->get_resolution() << "\n"
                 << "origin: [" << map_->get_origin_x() << ", " << map_->get_origin_y() << ", 0.0]\n"
                 << "width: " << map_->get_width() << "\n"
                 << "height: " << map_->get_height() << "\n";
            meta.close();

            response->success = true;
            response->file_path = pgm_path;
            RCLCPP_INFO(this->get_logger(), "Map saved to %s", pgm_path.c_str());
        } else {
            response->success = false;
            response->file_path = "";
            RCLCPP_ERROR(this->get_logger(), "Failed to save map to %s", pgm_path.c_str());
        }
    }

    std::shared_ptr<sdf_slam::SdfMap> map_;
    sdf_slam::EkfLocalization ekf_;
    std::shared_ptr<sdf_slam::IcpMatcher> icp_;
    std::shared_ptr<sdf_slam::LoopDetector> loop_detector_;
    std::shared_ptr<sdf_slam::PoseGraph> pose_graph_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occ_map_pub_;
    rclcpp::Publisher<sdf_slam::msg::SdfMap>::SharedPtr sdf_map_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    rclcpp::Service<sdf_slam::srv::SaveMap>::SharedPtr save_map_srv_;

    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    std::mutex mutex_;
    rclcpp::Time last_imu_time_;
    int node_count_;
    nav_msgs::msg::Path path_msg_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SlamNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
