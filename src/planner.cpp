
#include "vlm_planning/planning/planner.h"
#include <array>
#include <utility>

namespace vlm_planning {

PlannerResult planMotion(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m,
    const TrajectoryScoreConfig& score_config,
    IntegrationMethod method
) {
    PlannerResult result{};

    // TODO 1:
    // Call your existing collision-aware
    // evaluateCandidateTrajectories() overload.
    //
    // Store its return value in result.evaluations.
    //
    // Pass:
    // initial_state, candidate_controls,
    // params, steps, dt_s,
    // obstacles, ego_radius_m, method
    result.evaluations = evaluateCandidateTrajectories(
        initial_state,
        candidate_controls,
        params,
        steps,
        dt_s,
        obstacles,
        ego_radius_m,
        method
    );
    // DO 2:
    // Call selectBestCandidate() using
    // result.evaluations and score_config.
    //
    // Store the returned optional index in
    // result.selected_index.
    result.selected_index = selectBestCandidate(
        result.evaluations,
        score_config
    );
    // TODO 3:
    // Determine the planner status.
    //
    // If result.selected_index has a value:
    //     status = TrajectorySelected
    //
    // Otherwise, if result.evaluations is empty:
    //     status = NoCandidates
    //
    // Otherwise:
    //     status = NoFeasibleTrajectory
    if(result.selected_index.has_value()){
        result.status = PlannerStatus::TrajectorySelected;
    } else if(result.evaluations.empty()){
        result.status = PlannerStatus::NoCandidates;
    } else{
        result.status = PlannerStatus::NoFeasibleTrajectory;
    }
    if(!result.selected_index.has_value()){
        result.braking_fallback = evaluateBrakingFallback(
            initial_state,
            params,
            steps,
            dt_s,
            obstacles,
            ego_radius_m,
            method
        );
    }
    return result;
}

CandidateEvaluation evaluateBrakingFallback(
    const BicycleState& initial_state,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m,
    IntegrationMethod method
) {
    // Hold the current steering angle.
    // Apply the maximum configured braking deceleration.
    const BicycleControl brake_control{
        initial_state.steering_rad,
        -params.max_braking_mps2
    };

    const std::array<BicycleControl, 1> controls{
        brake_control
    };

    // TODO 1:
    // Call the existing collision-aware
    // evaluateCandidateTrajectories() overload.
    //
    // Pass initial_state, controls, params,
    // steps, dt_s, obstacles, ego_radius_m, method.
    //
    // Store the returned vector in evaluations.
    auto evaluations = evaluateCandidateTrajectories(
        initial_state,
        controls,
        params,
        steps,
        dt_s,
        obstacles,
        ego_radius_m,
        method
    );
    // TODO 2:
    // Return the first evaluation using std::move().
    //
    // We supplied exactly one control,
    // so the existing evaluator returns one result.
    
    return std::move(evaluations.front());
}
} // namespace vlm_planning