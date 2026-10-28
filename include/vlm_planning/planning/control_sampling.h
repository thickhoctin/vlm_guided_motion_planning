
#pragma once

#include <span>
#include <vector>

#include "vlm_planning/dynamics/bicycle_model.h"

namespace vlm_planning {

[[nodiscard]]
std::vector<BicycleControl> sampleControlGrid(
    std::span<const double> steering_angles_rad,
    std::span<const double> accelerations_mps2
);

} // namespace vlm_planning
