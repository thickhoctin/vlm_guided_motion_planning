
#pragma once

#include <span>

#include "vlm_planning/dynamics/bicycle_model.h"

namespace vlm_planning {

struct CircleObstacle {
    double x_m{};
    double y_m{};
    double radius_m{};
};

[[nodiscard]]
bool trajectoryCollidesWithCircles(
    std::span<const BicycleState> states,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m
);

[[nodiscard]]
bool trajectoryWithinRouteCorridor(
    std::span<const BicycleState> trajectory,
    std::span<const BicycleState> reference_path,
    double max_center_offset_m
);

} // namespace vlm_planning
