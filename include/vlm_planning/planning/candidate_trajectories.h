
#pragma once

#include <cstddef>
#include <span>
#include <vector>
#include <optional>
#include <string>

#include "vlm_planning/dynamics/bicycle_model.h"
#include "vlm_planning/safety/collision_check.h"

namespace vlm_planning {

struct CandidateTrajectory {
    BicycleControl control{};
    std::vector<BicycleState> states{};
};

[[nodiscard]]
std::vector<CandidateTrajectory> generateCandidateTrajectories(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    IntegrationMethod method = IntegrationMethod::Midpoint
);

struct CandidateEvaluation {
    BicycleControl control{};

    // Contains simulated states only when feasible.
    std::optional<std::vector<BicycleState>> states{};

    // Contains a diagnostic message when rejected.
    std::string rejection_reason{};

    [[nodiscard]]
    bool feasible() const noexcept {
        return states.has_value();
    }
};

[[nodiscard]]
std::vector<CandidateEvaluation> evaluateCandidateTrajectories(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    IntegrationMethod method = IntegrationMethod::Midpoint
);

[[nodiscard]]
std::vector<CandidateEvaluation> evaluateCandidateTrajectories(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m,
    IntegrationMethod method = IntegrationMethod::Midpoint
);

} // namespace vlm_planning
