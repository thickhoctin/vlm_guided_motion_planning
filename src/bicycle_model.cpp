
#include "vlm_planning/dynamics/bicycle_model.h"

#include <cmath>
#include <stdexcept>
#include <numbers>
#include <algorithm>


namespace vlm_planning {

namespace {

void validateBicycleInputs(
    const BicycleState& state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
) {
    // Move your existing validation checks here.
    if(!std::isfinite(params.wheelbase_m) || params.wheelbase_m <= 0){
        throw std::invalid_argument("Invalid wheelbase parameter");
    }
    if(!std::isfinite(dt_s) || dt_s <= 0){
        throw std::invalid_argument("invalid time intervals");
    }
    if(!std::isfinite(control.steering_rad) || !std::isfinite(control.acceleration_mps2)){
        throw std::invalid_argument("invalid control params");
    }
    if(!std::isfinite(state.speed_mps) ||
        !std::isfinite(state.x_m) ||
        !std::isfinite(state.y_m) ||
        !std::isfinite(state.yaw_rad)
    ){
        throw std::invalid_argument("Invalid state");
    }
    if(!std::isfinite(params.max_abs_steering_rad) || params.max_abs_steering_rad <= 0.0 ||
    params.max_abs_steering_rad >= std::numbers::pi / 2){
        throw std::invalid_argument("Invalid max absolut steering rad");
    }
    if(std::abs(control.steering_rad) >= std::numbers::pi / 2){
        throw std::invalid_argument("Invalid steering rad");
    }
    if(!std::isfinite(params.max_acceleration_mps2) || params.max_acceleration_mps2<= 0.0){
        throw std::invalid_argument("Invalid max absolut acceleration");
    }
    if(!std::isfinite(params.max_braking_mps2) || params.max_braking_mps2 <= 0.0){
        throw std::invalid_argument("Invalid max braking");
    }
    if(std::abs(control.steering_rad) > params.max_abs_steering_rad){
        throw std::invalid_argument("Steering rad must smaller than maximum steering rad");
    }
    if(control.acceleration_mps2 < -params.max_braking_mps2 || control.acceleration_mps2 > params.max_acceleration_mps2){
        throw std::invalid_argument("Invalid acceleration");
    }
    if(!std::isfinite(params.max_speed_mps) || params.max_speed_mps <= 0.0){
        throw std::invalid_argument("Invalid max speed");
    }
    if (state.speed_mps < 0.0 ||
        state.speed_mps > params.max_speed_mps) {
        throw std::invalid_argument(
            "Current vehicle speed is outside allowed range"
        );
    }
    double v_next = state.speed_mps + control.acceleration_mps2 * dt_s;
    if (v_next > params.max_speed_mps){
        throw std::invalid_argument("Command accelerates the vehicle beyond max speed");
    }

    // validate state.sterring_rad
    if(!std::isfinite(state.steering_rad) || std::abs(state.steering_rad) >= params.max_abs_steering_rad){
        throw std::invalid_argument("Invalid steering rad");
    }
    if(params.max_steering_rate_radps.has_value()){
        if(!std::isfinite(params.max_steering_rate_radps.value()) || params.max_steering_rate_radps <= 0.0){
            throw std::invalid_argument("Invalid maximum steering rate limit");
    }
    }
    
    float tolerance = 1e-12;
    if(std::abs(control.steering_rad - state.steering_rad) - params.max_steering_rate_radps.value() * dt_s > tolerance){
        throw std::invalid_argument("Excessive changes");
    }
}

double effectiveMotionDuration(
    const BicycleState& state,
    const BicycleControl& control,
    double dt_s
) {
    // Preconditions:
    // The shared validation helper has already run.

    if (control.acceleration_mps2 >= 0.0) {
        return dt_s;
    }
    
    // TODO 4:
    // Compute time until full stop:
    // t_stop = initial_speed / braking_magnitude
    double t_stop = -state.speed_mps / control.acceleration_mps2;
    // TODO 5:
    // Return the smaller of dt_s and t_stop.

    return std::min(dt_s, t_stop);
}

} // anonymous namespace

BicycleState stepBicycleEuler(
    const BicycleState& state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
) {
    BicycleState next = state;
    validateBicycleInputs(state, control, params, dt_s);
    const double motion_dt_s = effectiveMotionDuration(state, control, dt_s);
    // TODO 1:
    // Update next.x_m using the OLD state.
    next.x_m += next.speed_mps * cos(state.yaw_rad) * motion_dt_s;
    // TODO 2:
    // Update next.y_m using the OLD state.
    next.y_m += next.speed_mps * sin(state.yaw_rad) * motion_dt_s;
    // TODO 3:
    // Update next.yaw_rad using wheelbase and steering.
    next.yaw_rad += state.speed_mps / params.wheelbase_m
                    * tan(control.steering_rad) * motion_dt_s;
    // TODO 4:
    // Update next.speed_mps using acceleration.
    next.speed_mps += control.acceleration_mps2*motion_dt_s;
    next.steering_rad = control.steering_rad;
    return next;
}

std::vector<BicycleState> simulateBicycleTrajectory(
    const BicycleState& initial_state,
    const BicycleControl& control,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    IntegrationMethod method
) {
    std::vector<BicycleState> trajectory;

    // Allocate space for the initial state and all future states.
    trajectory.reserve(steps + 1);
    BicycleState next{};
    // Store the initial state as the first trajectory element.
    trajectory.push_back(initial_state);
    for (std::size_t i = 0; i < steps; ++i) {
        // Retrieve the most recent state from trajectory.
        BicycleState& recent = trajectory.back();
        // Use your existing stepBicycleEuler() to compute
        // the next state.
        switch (method)
        {
        case IntegrationMethod::Euler:
            next = stepBicycleEuler(recent, control,params,dt_s);
            break;
        case  IntegrationMethod::Midpoint:
            next = stepBicycleMidpoint(recent, control, params, dt_s);
            break;
        default:
            throw std::invalid_argument("Unknow integration method");
            break;
        }
        // TODO 4:
        // Append the new state to trajectory.
        trajectory.push_back(next);
    }

    return trajectory;
}

BicycleState stepBicycleMidpoint(
    const BicycleState& state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
) {
    // TODO 1:
    // Reuse the input validation from stepBicycleEuler().
    // Avoid duplicating validation logic.
    //
    // If validation is currently inside stepBicycleEuler(),
    // consider extracting it into a file-local helper.
    validateBicycleInputs(state, control, params, dt_s);
    const double motion_dt_s = effectiveMotionDuration(state, control, dt_s);
    // TODO 2:
    // Calculate midpoint velocity.
    double midpointVelocity = state.speed_mps + 1.0 / 2.0 * control.acceleration_mps2 * motion_dt_s;
    // TODO 3:
    // Calculate midpoint heading using the OLD velocity.
    double midpointHeading = state.yaw_rad + 1.0 / 2.0 * state.speed_mps / params.wheelbase_m * tan(control.steering_rad) * motion_dt_s;
    BicycleState next = state;

    // TODO 4:
    // Calculate next.x_m using midpoint velocity and heading.
    next.x_m += midpointVelocity * cos(midpointHeading) * motion_dt_s; 
    // TODO 5:
    // Calculate next.y_m using midpoint velocity and heading.
    next.y_m += midpointVelocity * sin(midpointHeading) * motion_dt_s;
    // TODO 6:
    // Calculate next.yaw_rad using midpoint velocity.
    next.yaw_rad += midpointVelocity / params.wheelbase_m * tan(control.steering_rad) * motion_dt_s;
    // TODO 7:
    // Calculate next.speed_mps.
    next.speed_mps += control.acceleration_mps2 * motion_dt_s;
    next.steering_rad = control.steering_rad;
    return next;
}

std::vector<BicycleState> simulateBicycleTrajectory(
    const BicycleState& initial_state,
    std::span<const BicycleControl> controls,
    const BicycleParams& params,
    double dt_s,
    IntegrationMethod method
) {
    std::vector<BicycleState> trajectory;

    trajectory.reserve(controls.size() + 1);
    trajectory.push_back(initial_state);

    for (const BicycleControl& control : controls) {
        const BicycleState& current = trajectory.back();

        BicycleState next{};

        switch (method) {
            case IntegrationMethod::Euler:
                // TODO 1:
                // Compute next using stepBicycleEuler().
                next = stepBicycleEuler(current, control, params, dt_s);
                break;

            case IntegrationMethod::Midpoint:
                // TODO 2:
                // Compute next using stepBicycleMidpoint().
                next = stepBicycleMidpoint(current, control, params, dt_s);
                break;

            default:
                throw std::invalid_argument(
                    "Unknown integration method"
                );
        }

        // TODO 3:
        // Append next to trajectory.
        trajectory.push_back(next);
    }

    return trajectory;
}


} // namespace vlm_planning
