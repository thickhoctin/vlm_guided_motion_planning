
#include "vlm_planning/control/trajectory_tracking.h"
#include "vlm_planning/control/pure_pursuit.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vlm_planning {

std::optional<std::size_t> selectLookaheadWaypoint(
    std::span<const BicycleState> trajectory,
    const BicycleState& ego_state,
    double lookahead_distance_m
) {
    if (!std::isfinite(ego_state.x_m) ||
        !std::isfinite(ego_state.y_m) ||
        !std::isfinite(ego_state.yaw_rad) ||
        !std::isfinite(lookahead_distance_m) ||
        lookahead_distance_m <= 0.0) {
        throw std::invalid_argument("Invalid lookahead configuration");
    }

    for (const BicycleState& state : trajectory) {
        if (!std::isfinite(state.x_m) ||
            !std::isfinite(state.y_m)) {
            throw std::invalid_argument(
                "Invalid trajectory waypoint"
            );
        }
    }

    const double c = std::cos(ego_state.yaw_rad);
    const double s = std::sin(ego_state.yaw_rad);

    std::optional<std::size_t> last_forward_index;

    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        const double dx =
            trajectory[i].x_m - ego_state.x_m;
        const double dy =
            trajectory[i].y_m - ego_state.y_m;

        if (!std::isfinite(dx) || !std::isfinite(dy)) {
            throw std::invalid_argument(
                "Invalid waypoint displacement"
            );
        }

        // TODO 1:
        // Transform the waypoint into the ego's forward axis.
        //
        // local_x = cos(yaw) * dx + sin(yaw) * dy
        const double local_x = c * dx + s * dy;
        // TODO 2:
        // If local_x is nonfinite, throw invalid_argument.
        // If local_x < 0.0, continue (waypoint behind).
        if(!std::isfinite(local_x)){
            throw std::invalid_argument("local X must be finite");
        }
        if(local_x < 0.0){
            continue;
        }
        // TODO 3:
        // Save i in last_forward_index.
        last_forward_index = i;
        // TODO 4:
        // Calculate distance using std::hypot(dx, dy).
        // Reject a nonfinite result.
        //
        // If distance >= lookahead_distance_m:
        //     return i;
        const double distance = std::hypot(dx, dy);
        if(!std::isfinite(distance)){
            throw std::invalid_argument("distance must be finite");
        }
        if(distance >= lookahead_distance_m){
            return i;
        }
    }

    // TODO 5:
    // Return last_forward_index.
    // If no forward waypoint exists,
    // it is already std::nullopt.
    return last_forward_index;
}

double computeLongitudinalAcceleration(
    const BicycleState& ego_state,
    double target_speed_mps,
    const BicycleParams& params,
    double speed_gain,
    double dt_s
) {
    if (!std::isfinite(params.max_speed_mps) ||
        params.max_speed_mps <= 0.0 ||
        !std::isfinite(params.max_acceleration_mps2) ||
        params.max_acceleration_mps2 <= 0.0 ||
        !std::isfinite(params.max_braking_mps2) ||
        params.max_braking_mps2 <= 0.0) {
        throw std::invalid_argument("Invalid vehicle speed limits");
    }

    if (!std::isfinite(ego_state.speed_mps) ||
        ego_state.speed_mps < 0.0 ||
        ego_state.speed_mps > params.max_speed_mps ||
        !std::isfinite(target_speed_mps) ||
        target_speed_mps < 0.0 ||
        target_speed_mps > params.max_speed_mps) {
        throw std::invalid_argument("Invalid current or target speed");
    }

    if (!std::isfinite(speed_gain) ||
        speed_gain <= 0.0 ||
        !std::isfinite(dt_s) ||
        dt_s <= 0.0) {
        throw std::invalid_argument("Invalid controller parameters");
    }

    // TODO 6:
    // Calculate speed error:
    // target_speed_mps - ego_state.speed_mps
    const double speed_error = target_speed_mps - ego_state.speed_mps;
    // TODO 7:
    // Calculate requested acceleration:
    // speed_gain * speed_error
    //
    // Reject a nonfinite result.
    double requested_accel = speed_gain * speed_error;
    // TODO 8:
    // Clamp requested acceleration between:
    // -params.max_braking_mps2
    // +params.max_acceleration_mps2
    requested_accel = std::clamp(requested_accel, -params.max_braking_mps2, params.max_acceleration_mps2);
    // TODO 9:
    // Prevent overshooting target speed in one step.
    //
    // max_target_acceleration = speed_error / dt_s
    //
    // If speed_error > 0:
    //     acceleration = min(
    //         acceleration, max_target_acceleration)
    //
    // If speed_error < 0:
    //     acceleration = max(
    //         acceleration, max_target_acceleration)
    //
    // If speed_error == 0, acceleration is already zero.
    
    const double max_target_acceleration = speed_error / dt_s;
    if (speed_error > 0){
        requested_accel = std::min(requested_accel, max_target_acceleration);
    } else if(speed_error < 0){
        requested_accel = std::max(requested_accel, max_target_acceleration);
    }
    // TODO 10:
    // Return the bounded acceleration.

    return requested_accel;
}

ClosedLoopTrackingResult simulateClosedLoopTracking(
    const BicycleState& initial_state,
    std::span<const BicycleState> reference_path,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    double lookahead_distance_m,
    double speed_gain,
    IntegrationMethod method
) {
    // Validate the shared tracking request.
    if (steps == 0 ||
        !std::isfinite(dt_s) || dt_s <= 0.0 ||
        !std::isfinite(lookahead_distance_m) ||
        lookahead_distance_m <= 0.0 ||
        !std::isfinite(speed_gain) ||
        speed_gain <= 0.0) {
        throw std::invalid_argument(
            "Invalid closed-loop tracking configuration"
        );
    }

    if (method != IntegrationMethod::Euler &&
        method != IntegrationMethod::Midpoint) {
        throw std::invalid_argument(
            "Unknown integration method"
        );
    }

    ClosedLoopTrackingResult result{};

    result.states.reserve(steps + 1);
    result.controls.reserve(steps);
    result.states.push_back(initial_state);

    for (std::size_t i = 0; i < steps; ++i) {

        // The latest state is the controller's feedback.
        const BicycleState current = result.states.back();

        // TODO 1:
        // Call selectLookaheadWaypoint() using:
        //   reference_path
        //   current
        //   lookahead_distance_m
        //
        // Store the optional index.
        std::optional<std::size_t> index = selectLookaheadWaypoint(
            reference_path,
            current,
            lookahead_distance_m
        );
        // TODO 2:
        // If no index is available:
        //   result.status = TrackingStatus::NoForwardWaypoint;
        //   return result;
        if(!index.has_value()){
            result.status = TrackingStatus::NoForwardWaypoint;
            return result;
        }
        // TODO 3:
        // Retrieve the selected reference waypoint.
        //
        // Use reference_path[*index].
        auto target = reference_path[*index];
        // TODO 4:
        // Calculate steering using your existing:
        // computePurePursuitSteering()
        //
        // Pass current, target, params, dt_s.
        double steering = computePurePursuitSteering(
            current,
            target,
            params,
            dt_s
        );
        // TODO 5:
        // Calculate acceleration using:
        // computeLongitudinalAcceleration()
        //
        // Pass:
        // current
        // target.speed_mps
        // params
        // speed_gain
        // dt_s
        const double accel = computeLongitudinalAcceleration(
            current,
            target.speed_mps,
            params,
            speed_gain,
            dt_s
        );
        // TODO 6:
        // Construct one BicycleControl from
        // the steering and acceleration results.
        BicycleControl current_control{steering, accel};
        // TODO 7:
        // Advance the vehicle by exactly one step.
        //
        // If method == IntegrationMethod::Euler:
        //     call stepBicycleEuler()
        //
        // Otherwise:
        //     call stepBicycleMidpoint()
        //
        // Use current, control, params, dt_s.
        BicycleState state{};
        if(method == IntegrationMethod::Euler){
            state = stepBicycleEuler(
                current,
                current_control,
                params,
                dt_s);
        } else{
            state = stepBicycleMidpoint(
                current,
                current_control,
                params,
                dt_s
            );
        }
        // TODO 8:
        // Append control to result.controls.
        // Append the next state to result.states.
        result.controls.push_back(current_control);
        result.states.push_back(state);
    }

    // TODO 9:
    // All requested timesteps were completed.
    // Set:
    // result.status = TrackingStatus::CompletedHorizon;
    result.status = TrackingStatus::CompletedHorizon;
    return result;
}

} // namespace vlm_planning