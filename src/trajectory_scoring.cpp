
#include "vlm_planning/planning/trajectory_scoring.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace vlm_planning {

std::optional<std::size_t> selectBestCandidate(
    std::span<const CandidateEvaluation> evaluations,
    const TrajectoryScoreConfig& config
) {
    // Validate shared configuration.
    if (!std::isfinite(config.target_x_m) ||
        !std::isfinite(config.target_y_m) ||
        !std::isfinite(config.target_speed_mps) ||
        config.target_speed_mps < 0.0) {
        throw std::invalid_argument("Invalid trajectory target");
    }

    if (!std::isfinite(config.position_weight) ||
        !std::isfinite(config.speed_weight) ||
        !std::isfinite(config.steering_weight) ||
        config.position_weight < 0.0 ||
        config.speed_weight < 0.0 ||
        config.steering_weight < 0.0 ||
        (config.position_weight == 0.0 &&
         config.speed_weight == 0.0 &&
         config.steering_weight == 0.0) ||
        !std::isfinite(config.steering_change_weight) ||
        !std::isfinite(config.steering_reference_rad) ||
        config.steering_change_weight < 0.0) {
        throw std::invalid_argument("Invalid scoring weights");
    }

    std::optional<std::size_t> best_index;
    double best_cost = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < evaluations.size(); ++i) {

        const CandidateEvaluation& candidate = evaluations[i];

        // TODO 1:
        // Skip rejected candidates with continue.
        // Use candidate.feasible().
        if(!candidate.feasible()){
            continue;
        }
        // A feasible candidate must have a terminal state.
        if (candidate.states->empty()) {
            throw std::invalid_argument(
                "Feasible candidate has no states"
            );
        }

        const BicycleState& final_state =
            candidate.states->back();

        if (!std::isfinite(final_state.x_m) ||
            !std::isfinite(final_state.y_m) ||
            !std::isfinite(final_state.speed_mps) ||
            !std::isfinite(candidate.control.steering_rad)) {
            throw std::invalid_argument(
                "Invalid feasible candidate data"
            );
        }

        // TODO 2:
        // Calculate:
        // dx = final_state.x_m - config.target_x_m
        // dy = final_state.y_m - config.target_y_m
        // dv = final_state.speed_mps - config.target_speed_mps
        const double dx = final_state.x_m - config.target_x_m;
        const double dy = final_state.y_m - config.target_y_m;
        const double dv = final_state.speed_mps - config.target_speed_mps;

        // TODO 3:
        // Calculate the weighted cost:
        //
        // position_weight * (dx*dx + dy*dy)
        // + speed_weight * dv*dv
        // + steering_weight * steering_rad*steering_rad
        //
        // Store the result in a variable named cost.
        const double steering_change = candidate.control.steering_rad - config.steering_reference_rad;
        const double weightedCost = config.position_weight * (dx * dx + dy * dy)
            + config.speed_weight * dv *dv 
            + config.steering_weight * candidate.control.steering_rad * candidate.control.steering_rad
            + config.steering_change_weight * steering_change * steering_change;
        // TODO 4:
        // Reject nonfinite cost using std::isfinite(cost).
        if(!std::isfinite(weightedCost)){
            throw std::invalid_argument("weighted cost must be finite");
        }
        // TODO 5:
        // If best_index is empty OR cost < best_cost:
        //   best_index = i;
        //   best_cost = cost;
        //
        // Important:
        // Use < instead of <=.
        // When two candidates tie, keep the earlier one.
        if(!best_index.has_value() || weightedCost < best_cost){
            best_index = i;
            best_cost = weightedCost;
        }
    }

    return best_index;
}

} // namespace vlm_planning