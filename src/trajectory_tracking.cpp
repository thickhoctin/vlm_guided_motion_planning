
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

PathTrackingMetrics computePathTrackingMetrics(
    std::span<const BicycleState> reference_path,
    const BicycleState& ego_state
) {
    if (reference_path.size() < 2 ||
        !std::isfinite(ego_state.x_m) ||
        !std::isfinite(ego_state.y_m)) {
        throw std::invalid_argument("Invalid tracking path");
    }

    const std::size_t n = reference_path.size();

    for (const auto& point : reference_path) {
        if (!std::isfinite(point.x_m) ||
            !std::isfinite(point.y_m)) {
            throw std::invalid_argument(
                "Nonfinite path coordinate"
            );
        }
    }

    // Distance from each waypoint to the end.
    std::vector<double> suffix_distance(n, 0.0);

    // TODO 1:
    // Iterate backward over path segments.
    //
    // Segment i-1 -> i has length:
    // std::hypot(dx, dy)
    //
    // suffix_distance[i-1] =
    //     suffix_distance[i] + segment_length
    //
    // Reject nonfinite lengths and sums.
    for(std::size_t i = n -1; i > 0; --i){
        const double dx = reference_path[i].x_m - reference_path[i-1].x_m;
        const double dy = reference_path[i].y_m - reference_path[i-1].y_m;

        const double segment_length = std::hypot(dx, dy);
        const double remaining = suffix_distance[i] + segment_length;
        if(!std::isfinite(remaining) || !std::isfinite(segment_length)){
            throw std::invalid_argument("Invalid path distance");
        }
        suffix_distance[i-1] = remaining;
    }
    double best_distance =
        std::numeric_limits<double>::infinity();

    PathTrackingMetrics result{};
    bool found_segment = false;

    for (std::size_t i = 0; i + 1 < n; ++i) {
        const auto& a = reference_path[i];
        const auto& b = reference_path[i + 1];

        const double dx = b.x_m - a.x_m;
        const double dy = b.y_m - a.y_m;
        const double length = std::hypot(dx, dy);

        if (!std::isfinite(length)) {
            throw std::invalid_argument(
                "Invalid path segment length"
            );
        }

        if (length == 0.0) {
            continue;
        }

        // TODO 2:
        // Calculate the projection fraction:
        //
        // rx = ego_state.x_m - a.x_m
        // ry = ego_state.y_m - a.y_m
        //
        // t = clamp(
        //   (rx*dx + ry*dy) / (length*length),
        //   0.0, 1.0
        // )
        //
        // Reject nonfinite intermediate results.
        const double rx = ego_state.x_m - a.x_m;
        const double ry = ego_state.y_m - a.y_m;
        const double t = std::clamp(
            (rx * dx + ry * dy) / (length * length),
            0.0,1.0
        );

        // TODO 3:
        // Calculate projection point:
        //
        // qx = a.x_m + t*dx
        // qy = a.y_m + t*dy
        //
        // Calculate distance from ego to Q
        // using std::hypot().
        const double qx = a.x_m + t * dx;
        const double qy = a.y_m + t * dy;
        const double distance_ego_to_Q = std::hypot(
            ego_state.x_m - qx, 
            ego_state.y_m - qy
        );
        // TODO 4:
        // If the distance to Q is smaller than
        // best_distance:
        //
        // Update best_distance.
        // Set found_segment = true.
        //
        // result.cross_track_error_m =
        //   (dx*ry - dy*rx) / length
        //
        // result.remaining_distance_m =
        //   (1.0-t)*length + suffix_distance[i+1]
        //
        // Reject nonfinite calculated values.
        if(distance_ego_to_Q < best_distance){
            best_distance = distance_ego_to_Q;
            found_segment = true;
            result.cross_track_error_m = (dx * ry - dy * rx) / length;
            result.remaining_distance_m = (1.0 - t) * length + suffix_distance[i + 1];
            if(!std::isfinite(result.cross_track_error_m) || !std::isfinite(result.remaining_distance_m)){
                throw std::invalid_argument("Invalid cross track error / reamining distance");
            }
        }
    }

    if (!found_segment) {
        throw std::invalid_argument(
            "Path has no usable segments"
        );
    }

    return result;
}

double computeStopApproachSpeedLimit(
    double remaining_distance_m,
    double cruise_speed_mps,
    double approach_deceleration_mps2,
    double stop_buffer_m
) {
    if (!std::isfinite(remaining_distance_m) ||
        remaining_distance_m < 0.0 ||
        !std::isfinite(cruise_speed_mps) ||
        cruise_speed_mps < 0.0 ||
        !std::isfinite(approach_deceleration_mps2) ||
        approach_deceleration_mps2 <= 0.0 ||
        !std::isfinite(stop_buffer_m) ||
        stop_buffer_m < 0.0) {
        throw std::invalid_argument(
            "Invalid stopping-speed configuration"
        );
    }

    // TODO 5:
    // available_distance =
    //   max(0, remaining_distance_m - stop_buffer_m)
    const double available_distance = std::max(0.0, remaining_distance_m - stop_buffer_m);
    // TODO 6:
    // speed_from_distance =
    //   sqrt(2 * approach_deceleration_mps2
    //          * available_distance)
    //
    // Reject nonfinite results.
    // Floating point tolerance
    const double scale = std::max({1.0, remaining_distance_m, stop_buffer_m});
    const double tolerance_m = 16.0 * std::numeric_limits<double>::epsilon() * scale;
    if(available_distance <= tolerance_m){
        return 0.0;
    }
    const double speed_from_distance = sqrt(2.0 * approach_deceleration_mps2 * available_distance);
    if(!std::isfinite(speed_from_distance)){
        throw std::invalid_argument("Invalid max speed to stop");
    }
    // TODO 7:
    // Return min(cruise_speed_mps,
    //            speed_from_distance).

    return std::min(cruise_speed_mps, speed_from_distance); 
}

double computeStopBufferWithResponseDelay(
    double stop_buffer_m,
    double current_speed_mps,
    double response_time_s
) {
    // TODO 1:
    // Validate that all three parameters are finite
    // and non-negative.
    // Throw std::invalid_argument otherwise.
    if(!std::isfinite(stop_buffer_m) || stop_buffer_m < 0.0 ||
    !std::isfinite(current_speed_mps) || current_speed_mps < 0.0 ||
    !std::isfinite(response_time_s) || response_time_s < 0.0)
    {
        throw std::invalid_argument("Invalid agument");
    }
    // TODO 2:
    // Calculate the additional distance traveled
    // during the assumed response delay:
    //
    // response_distance =
    //     current_speed_mps * response_time_s
    const double response_distance = current_speed_mps * response_time_s;
    // TODO 3:
    // Calculate:
    //
    // compensated_buffer =
    //     stop_buffer_m + response_distance
    const double compensated_buffer = stop_buffer_m + response_distance;
    // TODO 4:
    // Reject a nonfinite result.
    if(!std::isfinite(compensated_buffer)){
        throw std::invalid_argument("Invalid compensated distance buffer");
    }
    // TODO 5:
    // Return the compensated stopping buffer.
    return compensated_buffer;
}

bool longitudinalCommandRespectsTarget(
    double current_speed_mps,
    double target_speed_mps,
    double proposed_acceleration_mps2,
    double dt_s
) {
    // TODO 1:
    // Validate:
    // - all values finite
    // - speeds >= 0
    // - dt_s > 0
    // Throw std::invalid_argument on invalid input.
    if(!std::isfinite(current_speed_mps) || current_speed_mps < 0.0 ||
        !std::isfinite(target_speed_mps) || target_speed_mps < 0.0 ||
        !std::isfinite(proposed_acceleration_mps2) ||
        !std::isfinite(dt_s) || dt_s <= 0.0){
        throw std::invalid_argument("Invalid longitudinal inputs");
    }
    // TODO 2:
    // Predict the next speed:
    //
    // predicted_speed =
    //     current_speed_mps
    //     + proposed_acceleration_mps2 * dt_s
    const double predicted_speed = current_speed_mps + proposed_acceleration_mps2 * dt_s;
    // TODO 3:
    // Reject nonfinite predicted speed.
    if(!std::isfinite(predicted_speed)){
        throw std::invalid_argument("Invalid predicted speed");
    }
    // TODO 4:
    // If current_speed >= target_speed:
    //     reject positive acceleration.
    //
    // Otherwise:
    //     reject positive acceleration if the
    //     predicted speed overshoots target_speed.
    //
    // Use a small numerical tolerance, e.g. 1e-9.
    constexpr double tolerance = 1e-9;
    if (current_speed_mps >= target_speed_mps && proposed_acceleration_mps2 > 0.0){
        return false;
    }
    if(predicted_speed > target_speed_mps + tolerance && proposed_acceleration_mps2 > 0.0){
        return false;
    }
    // TODO 5:
    // Reject predicted reverse motion below -1e-9.
    //
    // Return true otherwise.
    
    if(predicted_speed < -tolerance){
        return false;
    }
    return true;
}

LongitudinalSupervisorState advanceLongitudinalSupervisor(
    const LongitudinalSupervisorState& state,
    const LongitudinalSupervisorInput& input,
    const LongitudinalSupervisorConfig& config
) {
    // TODO 1: Validate all numeric values.
    // Input speeds/distances must be finite and >= 0.
    // Config:
    // - cruise speed > 0
    // - entry margin >= 0 and < cruise speed
    // - stop buffer and tolerance >= 0
    // - capture speed > 0
    // - capture target speed >= 0 and <= cruise speed
    // State's max_allowed_speed_mps must be finite, >= 0.
    // Throw std::invalid_argument for invalid values.
    if(!std::isfinite(state.max_allowed_speed_mps) || state.max_allowed_speed_mps < 0.0 ||
    !std::isfinite(input.actual_speed_mps) || input.actual_speed_mps < 0.0 ||
    !std::isfinite(input.remaining_distance_m) || input.remaining_distance_m < 0.0 ||
    !std::isfinite(input.raw_target_speed_mps) || input.raw_target_speed_mps < 0.0 ||
    config.cruise_speed_mps <= 0 || config.approach_entry_margin_mps < 0.0 || config.approach_entry_margin_mps >= config.cruise_speed_mps ||
    config.stop_buffer_m < 0.0 || config.stop_tolerance_m < 0.0 ||
    config.capture_speed_mps <= 0.0 || config.capture_target_speed_mps < 0.0 || config.capture_target_speed_mps > config.cruise_speed_mps
    ){
        throw std::invalid_argument("Invalid Longitudinal Supervisor parameters");
    }
    // Also reject unknown enum values:
    switch (state.phase) {
        case LongitudinalPhase::Cruise:
        case LongitudinalPhase::StopApproach:
        case LongitudinalPhase::StopHold:
        case LongitudinalPhase::EmergencyBrake:
            break;

        default:
            throw std::invalid_argument(
                "Unknown longitudinal phase"
            );
    }

    // TODO 2: Emergency has highest priority.
    // If requested OR already in EmergencyBrake:
    // return {EmergencyBrake, 0.0}.
    if(input.emergency_requested || state.phase == vlm_planning::LongitudinalPhase::EmergencyBrake){
        return {LongitudinalPhase::EmergencyBrake, 0.0};
    }
    // TODO 3: StopHold is latched.
    // If already StopHold:
    // return {StopHold, 0.0}.
    if(state.phase == LongitudinalPhase::StopHold){
        return {LongitudinalPhase::StopHold, 0.0};
    }
    // TODO 4: Check whether the vehicle
    // is eligible for stop capture.
    //
    // Conditions:
    //   input.has_moved
    //   actual_speed < capture_speed
    //   abs(remaining - buffer) <= tolerance
    //   raw_target <= capture_target_speed
    //
    // If true:
    //   return {StopHold, 0.0}.
    if(input.has_moved && input.actual_speed_mps < config.capture_speed_mps &&
    std::abs(input.remaining_distance_m - config.stop_buffer_m) <= config.stop_tolerance_m &&
    input.raw_target_speed_mps <= config.capture_target_speed_mps){
        return {LongitudinalPhase::StopHold, 0.0};
    }
    // TODO 5: If already in StopApproach:
    //
    // next_max_speed = min(
    //     state.max_allowed_speed_mps,
    //     input.raw_target_speed_mps
    // );
    //
    // return {StopApproach, next_max_speed};
    if(state.phase == LongitudinalPhase::StopApproach){
        const double next_max_speed = std::min(
            state.max_allowed_speed_mps,
            input.raw_target_speed_mps
        );
        return {LongitudinalPhase::StopApproach, next_max_speed};
    }
    // TODO 6: Determine whether to enter
    // StopApproach from Cruise.
    //
    // Require input.has_moved and:
    //
    // raw_target_speed <
    //     cruise_speed - approach_entry_margin
    //
    // Return {StopApproach, raw_target_speed}.
    if(input.has_moved && input.raw_target_speed_mps < config.cruise_speed_mps - config.approach_entry_margin_mps){
        return {LongitudinalPhase::StopApproach, input.raw_target_speed_mps};
    }
    // TODO 7: Otherwise remain in Cruise.
    //
    // Return {Cruise, raw_target_speed}.

    return {LongitudinalPhase::Cruise, input.raw_target_speed_mps};
}

} // namespace vlm_planning