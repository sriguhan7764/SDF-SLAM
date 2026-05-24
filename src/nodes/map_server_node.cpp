#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/srv/get_map.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include "sdf_slam/msg/sdf_map.hpp"
#include <fstream>
#include <vector>

using std::placeholders::_1;
using std::placeholders::_2;

class MapServerNode : public rclcpp::Node {
public:
    MapServerNode() : Node("map_server_node") {
        this->declare_parameter("map_file", "");
        
        std::string map_file = this->get_parameter("map_file").as_string();
        if (map_file.empty()) {
            RCLCPP_ERROR(this->get_logger(), "No map_file parameter provided.");
            rclcpp::shutdown();
            return;
        }

        // Simplistic PGM loader (for demonstration). In a real implementation, 
        // we'd read the associated YAML file to get metadata.
        load_pgm(map_file);

        get_map_srv_ = this->create_service<nav_msgs::srv::GetMap>(
            "get_map", std::bind(&MapServerNode::get_map_callback, this, _1, _2));
            
        map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", 1);
        
        timer_ = this->create_wall_timer(
            std::chrono::seconds(5), std::bind(&MapServerNode::publish_map, this));
            
        RCLCPP_INFO(this->get_logger(), "Map Server initialized. Serving %s", map_file.c_str());
    }

private:
    void load_pgm(const std::string& filename) {
        std::ifstream file(filename, std::ios::binary);
        if (!file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open map file %s", filename.c_str());
            return;
        }

        std::string format;
        file >> format;
        if (format != "P5") {
            RCLCPP_ERROR(this->get_logger(), "Map file must be in P5 PGM format.");
            return;
        }

        int width, height, max_val;
        file >> width >> height >> max_val;
        file.ignore(256, '\n'); // Skip to binary data

        map_msg_.header.frame_id = "map";
        map_msg_.info.width = width;
        map_msg_.info.height = height;
        map_msg_.info.resolution = 0.05; // Hardcoded for this example
        map_msg_.info.origin.position.x = -(width * 0.05) / 2.0;
        map_msg_.info.origin.position.y = -(height * 0.05) / 2.0;
        
        map_msg_.data.resize(width * height);
        
        std::vector<unsigned char> buffer(width * height);
        file.read(reinterpret_cast<char*>(buffer.data()), buffer.size());

        for (int r = height - 1; r >= 0; --r) {
            for (int c = 0; c < width; ++c) {
                unsigned char pixel = buffer[r * width + c];
                int idx = (height - 1 - r) * width + c;
                
                if (pixel == 255) { // Free
                    map_msg_.data[idx] = 0;
                } else if (pixel == 128) { // Unknown (approx center)
                    map_msg_.data[idx] = -1;
                } else { // Occupied
                    map_msg_.data[idx] = 100;
                }
            }
        }
    }

    void publish_map() {
        map_msg_.header.stamp = this->now();
        map_pub_->publish(map_msg_);
    }

    void get_map_callback(const std::shared_ptr<nav_msgs::srv::GetMap::Request>,
                          std::shared_ptr<nav_msgs::srv::GetMap::Response> response) {
        response->map = map_msg_;
    }

    nav_msgs::msg::OccupancyGrid map_msg_;
    rclcpp::Service<nav_msgs::srv::GetMap>::SharedPtr get_map_srv_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MapServerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
