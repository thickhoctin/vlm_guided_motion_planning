
#pragma once

#include <cstddef>
#include <optional>
#include <span>

#include "vlm_planning/planning/candidate_trajectories.h"

namespace vlm_planning {

struct TrajectoryScoreConfig {
    double target_x_m{};
    double target_y_m{};
    double target_speed_mps{};

    double position_weight{1.0};
    double speed_weight{1.0};
    double steering_weight{1.0};

    double steering_change_weight{0.0};
    double steering_reference_rad{0.0};
};

// Returns the original index of the best feasible candidate.
// Returns std::nullopt when none is feasible.
[[nodiscard]]
std::optional<std::size_t> selectBestCandidate(
    std::span<const CandidateEvaluation> evaluations,
    const TrajectoryScoreConfig& config
);

} // namespace vlm_planning