
#include "vlm_planning/adapters/carla/carla_adapter.h"

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <algorithm>

namespace vlm_planning {

BicycleState carlaObservationToBicycleState(
    const CarlaEgoObservation2D& observation,
    double actor_to_rear_axle_m
) {
    if (!std::isfinite(observation.actor_x_m) ||
        !std::isfinite(observation.actor_y_m) ||
        !std::isfinite(observation.yaw_deg) ||
        !std::isfinite(observation.velocity_x_mps) ||
        !std::isfinite(observation.velocity_y_mps) ||
        !std::isfinite(observation.steering_rad_right) ||
        !std::isfinite(actor_to_rear_axle_m) ||
        actor_to_rear_axle_m < 0.0) {
        throw std::invalid_argument(
            "Invalid CARLA observation"
        );
    }

    const double yaw_carla_rad =
        observation.yaw_deg * std::numbers::pi / 180.0;

    const double c = std::cos(yaw_carla_rad);
    const double s = std::sin(yaw_carla_rad);

    // TODO 1:
    // Calculate the rear axle position
    // in CARLA coordinates:
    //
    // rear_x = actor_x_m - offset * cos(yaw)
    // rear_y = actor_y_m - offset * sin(yaw)
    const double rear_x = observation.actor_x_m - actor_to_rear_axle_m * c;
    const double rear_y = observation.actor_y_m - actor_to_rear_axle_m * s;
    // TODO 2:
    // Project CARLA velocity onto the forward axis:
    //
    // forward_speed =
    //     velocity_x_mps * cos(yaw)
    //   + velocity_y_mps * sin(yaw)
    //
    // Do not use the magnitude of the XY velocity.
    // That would include sideways motion.
    double forward_speed = observation.velocity_x_mps * c + observation.velocity_y_mps * s;
    // TODO 3:
    // Reject nonfinite derived values.
    // Reject negative forward speed because our
    // current bicycle model does not support reverse.
    if(!std::isfinite(forward_speed)){
        throw std::invalid_argument("Invalid forward speed");
    }

    constexpr double kReverseNoiseTolerance = 0.001;
    if(forward_speed < -kReverseNoiseTolerance){
        throw std::invalid_argument(
            "Reverse vehicle motion is not supported"
        );
    }
    forward_speed = std::max(0.0, forward_speed);
    // TODO 4:
    // Return BicycleState:
    //
    // x_m          = rear_x
    // y_m          = -rear_y
    // yaw_rad      = -yaw_carla_rad
    // speed_mps    = forward_speed
    // steering_rad = -observation.steering_rad_right

    return BicycleState{rear_x, -rear_y, -yaw_carla_rad, forward_speed, -observation.steering_rad_right};
}

CarlaAckermannCommand bicycleControlToCarlaAckermann(
    const BicycleState& ego_state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
) {
    // Reuse the existing bicycle-model validation
    // and predict the next requested speed.
    const BicycleState predicted = stepBicycleMidpoint(
        ego_state,
        control,
        params,
        dt_s
    );

    // TODO 5:
    // Convert steering to CARLA's right-positive sign.
    //
    // steer_rad_right = -control.steering_rad
    const double steer_rad_right = -control.steering_rad;
    // TODO 6:
    // Get the steering rate:
    //
    // params.max_steering_rate_radps.value_or(0.0)
    //
    // CARLA uses 0 to request the fastest
    // available Ackermann steering response.
    const double rate = params.max_steering_rate_radps.value_or(0.0);
    // TODO 7:
    // Construct and return CarlaAckermannCommand:
    //
    // steer_rad_right
    // steer_speed_radps
    // predicted.speed_mps
    // control.acceleration_mps2

    return CarlaAckermannCommand{steer_rad_right, rate, predicted.speed_mps, control.acceleration_mps2};
}

} // namespace vlm_planning
