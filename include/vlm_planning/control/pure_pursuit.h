
#pragma once

#include "vlm_planning/dynamics/bicycle_model.h"

namespace vlm_planning {

// Returns the desired front-wheel steering angle in radians.
// Only x_m and y_m are read from lookahead_state.
// Coordinates use the planner's right-handed XY frame.
// Ego position is assumed to be the bicycle's rear-axle point.
[[nodiscard]]
double computePurePursuitSteering(
    const BicycleState& ego_state,
    const BicycleState& lookahead_state,
    const BicycleParams& params,
    double dt_s
);

} // namespace vlm_planning