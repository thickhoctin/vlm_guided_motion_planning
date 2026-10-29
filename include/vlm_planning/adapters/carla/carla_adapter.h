
#pragma once

#include "vlm_planning/dynamics/bicycle_model.h"

namespace vlm_planning {

// Values received from CARLA, expressed in CARLA conventions.
struct CarlaEgoObservation2D {
    double actor_x_m{};
    double actor_y_m{};
    double yaw_deg{};
    double velocity_x_mps{};
    double velocity_y_mps{};

    // Front-wheel steering, radians, right-positive.
    // Must be measured or estimated and converted
    // into this convention by the Python adapter.
    double steering_rad_right{};
};

// Values to send to CARLA's Ackermann controller.
struct CarlaAckermannCommand {
    double steer_rad_right{};
    double steer_speed_radps{};
    double speed_mps{};
    double acceleration_mps2{};
};

[[nodiscard]]
BicycleState carlaObservationToBicycleState(
    const CarlaEgoObservation2D& observation,
    double actor_to_rear_axle_m
);

[[nodiscard]]
CarlaAckermannCommand bicycleControlToCarlaAckermann(
    const BicycleState& ego_state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
);

} // namespace vlm_planning
