#pragma once

#include "sdf_slam/sdf_map.hpp"
#include <Eigen/Dense>

namespace sdf_slam {

class RayCaster {
public:
    RayCaster(const SdfMap& map);

    /**
     * @brief Cast a single ray from the pose (x, y, theta) and return the expected range.
     * @param pose The sensor pose [x, y, theta]
     * @param angle The angle of the beam relative to the sensor heading
     * @param max_range The maximum range of the sensor
     * @return The expected range, or max_range if no surface is hit
     */
    float cast_ray(const Eigen::Vector3f& pose, float angle, float max_range) const;

private:
    const SdfMap& map_;
};

} // namespace sdf_slam
