
#include "vlm_planning/planning/candidate_trajectories.h"

#include <utility>
#include <cmath>
#include <stdexcept>

namespace vlm_planning {

std::vector<CandidateTrajectory> generateCandidateTrajectories(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    IntegrationMethod method
) {
    std::vector<CandidateTrajectory> candidates;
    candidates.reserve(candidate_controls.size());

    // TODO 1:
    // Iterate over every BicycleControl in candidate_controls.
    for(const auto& candidate : candidate_controls){
        // TODO 2:
        // Call your existing simulateBicycleTrajectory()
        // using the current control, steps, dt_s, and method.
        //
        // Store the resulting vector of BicycleState.
        std::vector<BicycleState> states = simulateBicycleTrajectory(initial_state, candidate, params, steps, dt_s, method);
        // TODO 3:
        // Append a CandidateTrajectory containing:
        //   - The control
        //   - The simulated states
        //
        // Use std::move() for the state vector to
        // avoid copying the entire trajectory.
        candidates.push_back(CandidateTrajectory{candidate, std::move(states)});
    }
    return candidates;
}

std::vector<CandidateEvaluation> evaluateCandidateTrajectories(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    IntegrationMethod method
) {
    // A planning evaluation must have a positive horizon.
    if (steps == 0) {
        throw std::invalid_argument(
            "Planning horizon must contain at least one step"
        );
    }

    if (!std::isfinite(dt_s) || dt_s <= 0.0) {
        throw std::invalid_argument("Invalid timestep");
    }

    if (method != IntegrationMethod::Euler &&
        method != IntegrationMethod::Midpoint) {
        throw std::invalid_argument(
            "Unknown integration method"
        );
    }

    std::vector<CandidateEvaluation> evaluations;
    evaluations.reserve(candidate_controls.size());

    for (const BicycleControl& control : candidate_controls) {
        CandidateEvaluation evaluation{};
        evaluation.control = control;

        try {
            // TODO 1:
            // Call your existing simulateBicycleTrajectory()
            // using initial_state, control, params,
            // steps, dt_s and method.
            //
            // Assign the resulting vector to:
            // evaluation.states
            evaluation.states = simulateBicycleTrajectory(
                initial_state,
                control,
                params,
                steps,
                dt_s,
                method
            );

        } catch (const std::invalid_argument& error) {
            // TODO 2:
            // Store error.what() in evaluation.rejection_reason.
            //
            // Leave evaluation.states empty.
            // The loop must continue to the next candidate.
            evaluation.rejection_reason = error.what();
            evaluation.states.reset();
        }

        // TODO 3:
        // Append evaluation to evaluations.
        // Use std::move() to avoid copying its state vector.
        evaluations.push_back(std::move(evaluation));
    }

    return evaluations;
}

std::vector<CandidateEvaluation> evaluateCandidateTrajectories(
    const BicycleState& initial_state,
    std::span<const BicycleControl> candidate_controls,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m,
    IntegrationMethod method
) {
    // Shared collision configuration must be valid,
    // even when there are no candidates.
    if (!std::isfinite(ego_radius_m) ||
        ego_radius_m <= 0.0) {
        throw std::invalid_argument(
            "Invalid ego collision radius"
        );
    }

    for (const CircleObstacle& obstacle : obstacles) {
        if (!std::isfinite(obstacle.x_m) ||
            !std::isfinite(obstacle.y_m) ||
            !std::isfinite(obstacle.radius_m) ||
            obstacle.radius_m <= 0.0) {
            throw std::invalid_argument(
                "Invalid obstacle geometry"
            );
        }
    }

    // Reuse the existing dynamics feasibility evaluation.
    auto evaluations = evaluateCandidateTrajectories(
        initial_state,
        candidate_controls,
        params,
        steps,
        dt_s,
        method
    );

    for (CandidateEvaluation& evaluation : evaluations) {

        // TODO 1:
        // If the candidate is already infeasible,
        // skip collision checking using 'continue'.
        //
        // Hint: evaluation.feasible()
        if(!evaluation.feasible()){
            continue;
        }
        // TODO 2:
        // Call trajectoryCollidesWithCircles()
        // using:
        //   *evaluation.states
        //   obstacles
        //   ego_radius_m
        bool collided = trajectoryCollidesWithCircles(
            *evaluation.states,
            obstacles,
            ego_radius_m
        );
        // TODO 3:
        // If a collision is detected:
        //   evaluation.states.reset();
        //   evaluation.rejection_reason =
        //       "Static obstacle collision";
        if(collided){
            evaluation.states.reset();
            evaluation.rejection_reason = "Static obstacle collision";
        }
    }

    return evaluations;
}

} // namespace vlm_planning
