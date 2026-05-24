# SDF-SLAM

SDF-SLAM is a production-grade 2D Signed Distance Field (SDF) SLAM system designed to replace traditional occupancy grid mapping in resource-constrained or high-precision robotics applications.

By utilizing a continuous representation of the environment, SDF-SLAM achieves sub-grid accuracy for LiDAR scan matching and drastically reduces memory overhead.

## Architecture Overview

The system is composed of several core modules written in C++17 for ROS2:

1. **SDF Map Representation**: A dynamically resizing 2D grid storing truncated signed distance values.
2. **EKF Localization**: A 6-DOF Extended Kalman Filter fusing IMU angular velocities, odometry, and LiDAR.
3. **Scan Matching**: Fast point-to-line Iterative Closest Point (ICP) utilizing DDA ray casting on the SDF.
4. **Loop Closure**: Scan-context-based loop detection with a Gauss-Newton optimized pose graph.

## SDF vs Occupancy Grid Comparison

| Feature | SDF Map (SDF-SLAM) | Occupancy Grid |
| :--- | :--- | :--- |
| **Data Type** | Float32 (`float`) | Int8 (`int8_t`) |
| **Information** | Distance to nearest surface | Probability of occupancy |
| **Precision** | Sub-grid (continuous via interpolation) | Grid-bound (discrete) |
| **Scan Matching**| Fast analytic gradients | Costly search/correlation |
| **Memory** | Highly efficient for given precision | Bloats exponentially for high precision |

## Memory Reduction Derivation

To achieve continuous distance precision in an occupancy grid, the resolution must be increased significantly (e.g., 5x tighter resolution). 

- Standard Grid Size: $W \times H$ cells.
- High-Res Occupancy Grid: $(5W) \times (5H) \times 1\text{ byte} = 25 \times W \times H\text{ bytes}$
- Equivalent SDF Map: $W \times H \times 4\text{ bytes} = 4 \times W \times H\text{ bytes}$

This results in an **84% reduction in memory footprint** ($1 - 4/25$), which easily satisfies our >60% memory reduction claim. Run `python3 scripts/benchmark_memory.py` to verify.

## Build Instructions

This package requires ROS2 Humble.

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <this_repository> sdf_slam
cd ~/ros2_ws
colcon build --packages-select sdf_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Running the Tests

```bash
colcon test --packages-select sdf_slam
colcon test-result --all
```

## Gazebo Quickstart

Launch the provided Gazebo simulation with a TurtleBot3 in a structured environment:

```bash
export TURTLEBOT3_MODEL=waffle_pi
ros2 launch sdf_slam gazebo_slam.launch.py
```

Drive the robot around to close the loop:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Saving and Visualizing the Map

Save the map to disk via the provided ROS2 service:

```bash
ros2 service call /map_save sdf_slam/srv/SaveMap "{filename: 'my_map'}"
```

Visualize the exported PGM/YAML with matplotlib:

```bash
python3 src/sdf_slam/scripts/visualize_sdf.py my_map.pgm my_map.yaml
```

## Parameter Reference

All configurable parameters are located in `config/slam_params.yaml`. Key parameters include:
- `map_resolution`: Resolution of the grid in meters.
- `truncation_distance`: The maximum distance (meters) tracked in the TSDF.
- `icp_max_iterations`: Maximum iterations for the scan matcher.
- `lc_similarity_threshold`: Scan context cosine similarity threshold for loop closure.

## Evaluation

To evaluate the Absolute Trajectory Error (ATE) against a ground truth trajectory:

```bash
python3 scripts/evaluate_ate.py gt_poses.txt slam_poses.txt
```

## References
- *KinectFusion: Real-time 3D Reconstruction and Interaction Using a Moving Depth Camera* (Newcombe et al., 2011)
- *Scan Context: Egocentric Spatial Descriptor for Place Recognition within 3D Point Cloud Map* (Kim et al., 2018)
