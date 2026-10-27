
#include "vlm_planning/dynamics/bicycle_model.h"

#include <cmath>
#include <stdexcept>

namespace vlm_planning {

BicycleState stepBicycleEuler(
    const BicycleState& state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
) {
    BicycleState next = state;
    if(!std::isfinite(params.wheelbase_m) || params.wheelbase_m <= 0){
        throw std::invalid_argument("Invalid wheelbase parameter");
    }
    if(!std::isfinite(dt_s) || dt_s <= 0){
        throw std::invalid_argument("invalid time intervals");
    }
    if(!std::isfinite(control.steering_rad) || !std::isfinite(control.acceleration_mps2)){
        throw std::invalid_argument("invalid control params");
    }
    if(!std::isfinite(state.speed_mps) ||
        !std::isfinite(state.x_m) ||
        !std::isfinite(state.y_m) ||
        !std::isfinite(state.yaw_rad)
    ){
        throw std::invalid_argument("Invalid state");
    }
    // TODO 1:
    // Update next.x_m using the OLD state.
    next.x_m += next.speed_mps * cos(state.yaw_rad) * dt_s;
    // TODO 2:
    // Update next.y_m using the OLD state.
    next.y_m += next.speed_mps * sin(state.yaw_rad) * dt_s;
    // TODO 3:
    // Update next.yaw_rad using wheelbase and steering.
    next.yaw_rad += state.speed_mps / params.wheelbase_m
                    * tan(control.steering_rad) * dt_s;
    // TODO 4:
    // Update next.speed_mps using acceleration.
    next.speed_mps += control.acceleration_mps2*dt_s;
    return next;
}

} // namespace vlm_planning
