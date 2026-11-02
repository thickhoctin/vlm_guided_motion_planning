
#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "vlm_planning/planning/trajectory_scoring.h"

namespace vlm_planning {

enum class PlannerStatus {
    TrajectorySelected,
    NoCandidates,
    NoFeasibleTrajectory
};

struct PlannerResult {
    PlannerStatus status{PlannerStatus::NoCandidates};

    std::optional<std::size_t> selected_index{};

    std::vector<CandidateEvaluation> evaluations{};

    // Evaluated only when normal trajectory selection fails.
    std::optional<CandidateEvaluation> braking_fallback{};
};

enum class ObstacleDecision {
    Continue,
    Avoid,
    StopRequested
};

enum class ObstacleStoppingStatus {
    NoObstacleAhead,
    Continue,
    BrakeRequired,
    InsufficientDistance
};

struct ObstacleStoppingAssessment {
    ObstacleStoppingStatus status{
        ObstacleStoppingStatus::NoObstacleAhead
    };

    // Distance until the first collision boundary.
    // Empty when no obstacle intersects
    // the forward straight-line path.
    std::optional<double> clearance_m{};

    // Braking distance + safety margin,
    // without the response delay.
    double immediate_stop_distance_m{};

    // Braking distance + response distance
    // + safety margin.
    double required_stop_distance_m{};
};

[[nodiscard]]
ObstacleStoppingAssessment assessForwardObstacleStopping(
    const BicycleState& ego,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m,
    double deceleration_mps2,
    double response_time_s,
    double safety_margin_m
);

[[nodiscard]]
ObstacleDecision decideObstacleResponse(
    const PlannerResult& result,
    bool nominal_trajectory_collides
);

[[nodiscard]]
PlannerResult planMotion(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m,
    const TrajectoryScoreConfig& score_config,
    IntegrationMethod method = IntegrationMethod::Midpoint,
    std::span<const BicycleState> reference_path={},
    double max_center_offset_m = 0.0
);

[[nodiscard]]
CandidateEvaluation evaluateBrakingFallback(
    const BicycleState& initial_state,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m,
    IntegrationMethod method = IntegrationMethod::Midpoint
);
} // namespace vlm_planning