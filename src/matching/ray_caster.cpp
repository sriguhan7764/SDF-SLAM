#include "sdf_slam/ray_caster.hpp"
#include "sdf_slam/sdf_utils.hpp"
#include <cmath>

namespace sdf_slam {

RayCaster::RayCaster(const SdfMap& map) : map_(map) {}

float RayCaster::cast_ray(const Eigen::Vector3f& pose, float angle, float max_range) const {
    float ray_angle = utils::normalize_angle(pose.z() + angle);
    float dir_x = std::cos(ray_angle);
    float dir_y = std::sin(ray_angle);

    // Fast DDA or simple sphere tracing
    // Since we have an SDF, we can use sphere tracing for fast ray casting
    float t = 0.0f;
    const float min_step = map_.get_resolution() * 0.1f;
    const float surface_threshold = 0.0f;

    while (t < max_range) {
        float px = pose.x() + t * dir_x;
        float py = pose.y() + t * dir_y;

        float dist = map_.get_distance(px, py);
        
        // If we hit the boundary of the unmapped region (trunc_dist), 
        // we can't reliably sphere trace. We should fallback to small steps.
        if (dist >= map_.get_trunc_dist() - 1e-4) {
            t += map_.get_resolution(); // Step by resolution in unmapped areas
            continue;
        }

        if (dist <= surface_threshold) {
            return t; // Hit a surface
        }

        // Sphere trace step
        t += std::max(dist, min_step);
    }

    return max_range;
}

} // namespace sdf_slam
