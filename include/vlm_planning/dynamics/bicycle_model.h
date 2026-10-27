
#pragma once

namespace vlm_planning {

struct BicycleState {
    double x_m{};
    double y_m{};
    double yaw_rad{};
    double speed_mps{};
};

struct BicycleControl {
    double steering_rad{};
    double acceleration_mps2{};
};

struct BicycleParams {
    double wheelbase_m{};
};

[[nodiscard]]
BicycleState stepBicycleEuler(
    const BicycleState& state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
);

} // namespace vlm_planning
