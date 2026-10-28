
#include "vlm_planning/planning/control_sampling.h"

#include <cmath>
#include <stdexcept>

namespace vlm_planning {

std::vector<BicycleControl> sampleControlGrid(
    std::span<const double> steering_angles_rad,
    std::span<const double> accelerations_mps2
) {
    std::vector<BicycleControl> candidates;

    // TODO 1:
    // Validate every steering angle.
    // Reject NaN or infinity using std::isfinite().
    // Throw std::invalid_argument.
    for (const auto& rad : steering_angles_rad){
        if(!std::isfinite(rad)){
            throw std::invalid_argument("Invalid steering angles");
        }
    }
    // TODO 2:
    // Validate every acceleration value.
    // Reject NaN or infinity.
    for (const auto& accel : accelerations_mps2){
        if(!std::isfinite(accel)){
            throw std::invalid_argument("Invalid acceleration");
        }
    }
    // TODO 3:
    // Create a nested for loop:
    //   Outer loop: steering_angles_rad
    //   Inner loop: accelerations_mps2
    //
    // Append one BicycleControl for each pair.
    //
    // Hint:
    // candidates.push_back(
    //     BicycleControl{steering, acceleration}
    // );
    for (std::size_t sr = 0; sr < steering_angles_rad.size(); ++sr){
        for(std::size_t a = 0; a < accelerations_mps2.size(); ++a){
            candidates.push_back(BicycleControl{steering_angles_rad[sr], accelerations_mps2[a]});
        }
    }
    return candidates;
}

} // namespace vlm_planning
