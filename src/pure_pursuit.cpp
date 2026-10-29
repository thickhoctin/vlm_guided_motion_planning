
#include "vlm_planning/control/pure_pursuit.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vlm_planning {

double computePurePursuitSteering(
    const BicycleState& ego_state,
    const BicycleState& lookahead_state,
    const BicycleParams& params,
    double dt_s
) {
    // Validate geometry and steering-related inputs.
    if (!std::isfinite(ego_state.x_m) ||
        !std::isfinite(ego_state.y_m) ||
        !std::isfinite(ego_state.yaw_rad) ||
        !std::isfinite(ego_state.steering_rad) ||
        !std::isfinite(lookahead_state.x_m) ||
        !std::isfinite(lookahead_state.y_m)) {
        throw std::invalid_argument("Invalid tracking position");
    }

    if (!std::isfinite(dt_s) || dt_s <= 0.0) {
        throw std::invalid_argument("Invalid controller timestep");
    }

    if (!std::isfinite(params.wheelbase_m) ||
        params.wheelbase_m <= 0.0 ||
        !std::isfinite(params.max_abs_steering_rad) ||
        params.max_abs_steering_rad <= 0.0 ||
        params.max_abs_steering_rad >= std::numbers::pi / 2.0 ||
        std::abs(ego_state.steering_rad) >
            params.max_abs_steering_rad) {
        throw std::invalid_argument("Invalid steering configuration");
    }

    if (params.max_steering_rate_radps.has_value()) {
        const double rate = *params.max_steering_rate_radps;

        if (!std::isfinite(rate) || rate <= 0.0) {
            throw std::invalid_argument("Invalid steering rate");
        }
    }

    const double dx =
        lookahead_state.x_m - ego_state.x_m;
    const double dy =
        lookahead_state.y_m - ego_state.y_m;

    const double distance_squared = dx * dx + dy * dy;

    if (!std::isfinite(distance_squared)) {
        throw std::invalid_argument("Invalid lookahead distance");
    }

    // Target equals current position.
    // Preserve steering rather than divide by zero.
    if (distance_squared == 0.0) {
        return ego_state.steering_rad;
    }

    const double c = std::cos(ego_state.yaw_rad);
    const double s = std::sin(ego_state.yaw_rad);

    const double local_x = c * dx + s * dy;

    // This first controller requires a target ahead
    // or directly to the side of the vehicle.
    if (local_x < 0.0) {
        throw std::invalid_argument(
            "Lookahead point is behind the vehicle"
        );
    }

    // TODO 1:
    // Convert the target to vehicle-local lateral Y.
    //
    // local_y = -sin(yaw) * dx + cos(yaw) * dy
    const double local_y = -s * dx + c * dy;

    // TODO 2:
    // Calculate Pure Pursuit curvature:
    //
    // curvature = 2.0 * local_y / distance_squared
    double curvature = 2.0 * local_y / distance_squared;
    // TODO 3:
    // Calculate steering using the wheelbase:
    //
    // steering = atan(params.wheelbase_m * curvature)

    // TODO 4:
    // Clamp steering to:
    // [-max_abs_steering_rad, +max_abs_steering_rad]
    //
    // Use std::clamp().
    double steering = std::clamp(atan(params.wheelbase_m * curvature), -params.max_abs_steering_rad, params.max_abs_steering_rad);
    // TODO 5:
    // If max_steering_rate_radps has a value:
    //
    // max_change = steering_rate * dt_s
    //
    // Ensure max_change is finite.
    //
    // Clamp steering to:
    // [ego_state.steering_rad - max_change,
    //  ego_state.steering_rad + max_change]
    if(params.max_steering_rate_radps.has_value()){
        double max_change = *params.max_steering_rate_radps * dt_s;
        steering = std::clamp(steering, ego_state.steering_rad - max_change, ego_state.steering_rad + max_change);
    }
    // Return the final bounded steering value.
    return steering;
}

} // namespace vlm_planning