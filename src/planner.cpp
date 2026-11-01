
#include "vlm_planning/planning/planner.h"
#include "vlm_planning/safety/collision_check.h"

#include <cmath>
#include <stdexcept>
#include <array>
#include <utility>
#include <algorithm>
#include <vector>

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
    IntegrationMethod method,
    std::span<const BicycleState> reference_path,
    double max_center_offset_m
) {
    PlannerResult result{};
    const bool corridor_enabled =
        max_center_offset_m > 0.0;

    if (!std::isfinite(max_center_offset_m) ||
        max_center_offset_m < 0.0 ||
        (corridor_enabled && reference_path.size() < 2) ||
        (!corridor_enabled && !reference_path.empty())) {
        throw std::invalid_argument(
            "Invalid planner corridor configuration"
        );
    }
    if(corridor_enabled){
        const std::array<BicycleState, 1> probe{
            initial_state
        };
        (void)trajectoryWithinRouteCorridor(
            probe, 
            reference_path,
            max_center_offset_m
        );
    }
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
    // Dynamics or obstacle checks may already have rejected this candidate
    if (corridor_enabled){
        for(auto& evaluation : result.evaluations){
            if(!evaluation.feasible()){
                continue;
            }
            const bool inside = trajectoryWithinRouteCorridor(
                *evaluation.states,
                reference_path,
                max_center_offset_m
            );
            if(!inside){
                evaluation.states.reset();
                evaluation.rejection_reason = "Route corridor violation";
            }
        }
    }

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
        if(corridor_enabled && result.braking_fallback->feasible()){
            const bool fallback_inside = trajectoryWithinRouteCorridor(
                *result.braking_fallback->states,
                reference_path,
                max_center_offset_m
            );
            if(!fallback_inside){
                result.braking_fallback->states.reset();
                result.braking_fallback->rejection_reason = "Route corridor violation";
            }
        }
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

ObstacleDecision decideObstacleResponse(
    const PlannerResult& result,
    bool nominal_trajectory_collides
) {
    switch (result.status)
    {
    case PlannerStatus::TrajectorySelected:{
        // TODO 1:
        // If result.status == TrajectorySelected,
        // verify that selected_index has a value.
        if(result.status == PlannerStatus::TrajectorySelected){
            if(!result.selected_index.has_value()){
                throw std::invalid_argument("No selected index");
            }
        }
        // TODO 2:
        // Verify that selected_index is within
        // result.evaluations and refers to
        // a feasible candidate.
        //
        // Invalid combinations should throw
        // std::invalid_argument.
        const std::size_t index = *result.selected_index;
        if(index >= result.evaluations.size()){
            throw std::invalid_argument("Selected index out of range");
        }
        if(!result.evaluations[index].feasible()){
            throw std::invalid_argument("Selected candidate is infeasible");
        }

        return nominal_trajectory_collides ? ObstacleDecision::Avoid : ObstacleDecision::Continue;
    }
    case PlannerStatus::NoCandidates: {
        if(result.selected_index.has_value() || !result.evaluations.empty()){
            throw std::invalid_argument("Inconsistent NoCandidates result");
        }
        return ObstacleDecision::StopRequested;
    }
    case PlannerStatus::NoFeasibleTrajectory: {
        if(result.selected_index.has_value() || !result.evaluations.empty()){
            throw std::invalid_argument( "Inconsistent NoFeasibleTrajectory result");
        }
        for(const auto& evaluation : result.evaluations){
            if(evaluation.feasible()){
                throw std::invalid_argument("Feasible candidate contradicts status");
            }
        }
        return ObstacleDecision::StopRequested;
    }
    default:
        throw std::invalid_argument("Unknown planner status");
        break;
    }
}

} // namespace vlm_planning
