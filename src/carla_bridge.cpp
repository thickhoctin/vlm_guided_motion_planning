
#include "vlm_planning/adapters/carla/carla_bridge.h"
#include "vlm_planning/planning/control_sampling.h"
#include "vlm_planning/planning/planner.h"
#include "vlm_planning/adapters/carla/carla_adapter.h"
#include "vlm_planning/control/pure_pursuit.h"
#include "vlm_planning/control/trajectory_tracking.h"
#include "vlm_planning/safety/collision_check.h"

#include <cmath>
#include <stdexcept>
#include <vector>
#include <exception>
#include <iostream>
#include <algorithm>
#include <array>

static int controlStepImpl(
    const VlmCarlaObservationC* observation,
    const VlmCarlaWaypointC* waypoints,
    size_t waypoint_count,
    const VlmCarlaConfigC* config,
    const VlmCarlaObstacleC* obstacles,
    size_t obstacle_count,
    VlmCarlaAckermannC* output,
    int* decision_out,
    VlmCarlaStopRiskC* risk_out
) {
    if (risk_out != nullptr) {
        *risk_out = VlmCarlaStopRiskC{};
    }
    if (decision_out != nullptr) {
        *decision_out = 0;
    }
    if (output == nullptr) {
        return 2;
    }
    
    if (observation == nullptr ||
        config == nullptr ||
        (waypoint_count > 0 && waypoints == nullptr) ||
        (obstacle_count > 0 && obstacles == nullptr)) {
        return 2;
    }

    *output = VlmCarlaAckermannC{};

    if (observation == nullptr ||
        config == nullptr ||
        (waypoint_count > 0 && waypoints == nullptr)) {
        return 2;
    }

    try {
        if (!std::isfinite(config->steering_rate_radps) ||
            config->steering_rate_radps < 0.0) {
            throw std::invalid_argument(
                "Invalid steering-rate configuration"
            );
        }
        
        if (!std::isfinite(config->stop_buffer_m) ||
            config->stop_buffer_m < 0.0 ||
            !std::isfinite(config->approach_deceleration_mps2) ||
            config->approach_deceleration_mps2 < 0.0) {
            throw std::invalid_argument(
                "Invalid route-end stopping configuration"
            );
        }
        if (!std::isfinite(config->stop_response_time_s) ||
            config->stop_response_time_s < 0.0) {
            throw std::invalid_argument(
                "Invalid stopping response time"
            );
        }

        if (config->planner_shadow_enabled < 0 ||
            config->planner_shadow_enabled > 2) {
            throw std::invalid_argument(
                "Invalid planner shadow mode"
            );
        }
        if (obstacle_count > 0 &&
            config->planner_shadow_enabled != 1) {
            throw std::invalid_argument(
                "Obstacle experiments require planner shadow mode"
            );
        }
        vlm_planning::BicycleParams params{};
        params.wheelbase_m = config->wheelbase_m;
        params.max_abs_steering_rad =
            config->max_abs_steering_rad;
        params.max_acceleration_mps2 =
            config->max_acceleration_mps2;
        params.max_braking_mps2 =
            config->max_braking_mps2;
        params.max_speed_mps =
            config->max_speed_mps;

        if (config->steering_rate_radps > 0.0) {
            params.max_steering_rate_radps =
                config->steering_rate_radps;
        }

        const vlm_planning::CarlaEgoObservation2D carla_ego{
            observation->x_m,
            observation->y_m,
            observation->yaw_deg,
            observation->velocity_x_mps,
            observation->velocity_y_mps,
            observation->steering_rad_right
        };

        const auto ego =
            vlm_planning::carlaObservationToBicycleState(
                carla_ego,
                config->rear_axle_offset_m
            );
        constexpr double ego_collision_radius_m = 1.0;
        std::vector<vlm_planning::BicycleState> reference;
        reference.reserve(waypoint_count);

        for (size_t i = 0; i < waypoint_count; ++i) {
            const auto& wp = waypoints[i];

            if (!std::isfinite(wp.speed_mps) ||
                wp.speed_mps < 0.0 ||
                wp.speed_mps > params.max_speed_mps) {
                throw std::invalid_argument(
                    "Invalid waypoint speed"
                );
            }

            // TODO 1:
            // Convert CARLA waypoint coordinates to
            // the planner's right-handed frame.
            //
            // x_planner = wp.x_m
            // y_planner = -wp.y_m
            //
            // Append BicycleState containing:
            // x_planner, y_planner,
            // yaw_rad = 0.0,
            // speed_mps = wp.speed_mps
            reference.push_back(vlm_planning::BicycleState{wp.x_m, -wp.y_m, 0.0, wp.speed_mps});
        }

        std::vector<vlm_planning::CircleObstacle> planner_obstacles;

        planner_obstacles.reserve(obstacle_count);

        for (std::size_t i = 0; i < obstacle_count; ++i) {
            const auto& obstacle = obstacles[i];

            // TODO 1:
            // Validate finite x, y and radius.
            if(!std::isfinite(obstacle.radius_m) || !std::isfinite(obstacle.x_m) || !std::isfinite(obstacle.y_m)){
                throw std::invalid_argument("Invalid obstacles");
            }
            // TODO 2:
            // Reject radius <= 0.
            if(obstacle.radius_m <= 0){
                throw std::invalid_argument("Invalid obstacles radius");
            }
            // TODO 3:
            // Convert CARLA coordinates:
            // x_planner = obstacle.x_m
            // y_planner = -obstacle.y_m
            const double x_planner = obstacle.x_m;
            const double y_planner = - obstacle.y_m;
            // TODO 4:
            // Append the converted CircleObstacle
            // to planner_obstacles.
            planner_obstacles.push_back(vlm_planning::CircleObstacle{x_planner, y_planner, obstacle.radius_m});
        }

        // Reuse your existing lookahead selector.
        const auto index =
            vlm_planning::selectLookaheadWaypoint(
                reference,
                ego,
                config->lookahead_distance_m
            );

        if (!index.has_value()) {
            return 1;
        }

        const auto& target = reference[*index];

        double requested_speed_mps = target.speed_mps;

        std::optional<vlm_planning::PathTrackingMetrics> metrics;
        if(reference.size() >=2){
            metrics = vlm_planning::computePathTrackingMetrics(reference, ego);
        }

        // if decel > 0
        if(config->approach_deceleration_mps2 > 0.0){
            if(!metrics.has_value()){
                throw std::invalid_argument("Stopping profile requires a path");
            }
            const double effective_stop_buffer_m = vlm_planning::computeStopBufferWithResponseDelay(
                config->stop_buffer_m,
                ego.speed_mps,
                config->stop_response_time_s
            );
            requested_speed_mps = vlm_planning::computeStopApproachSpeedLimit(
                metrics->remaining_distance_m,
                target.speed_mps,
                config->approach_deceleration_mps2,
                effective_stop_buffer_m
            );
        }

        // TODO 2:
        // Calculate steering using:
        // vlm_planning::computePurePursuitSteering()
        //
        // Arguments:
        // ego, target, params, config->dt_s
        const double steering = vlm_planning::computePurePursuitSteering(
            ego,
            target,
            params,
            config->dt_s
        );
        // TODO 3:
        // Calculate acceleration using:
        // vlm_planning::computeLongitudinalAcceleration()
        //
        // Arguments:
        // ego, target.speed_mps, params,
        // config->speed_gain, config->dt_s
        const double accel = vlm_planning::computeLongitudinalAcceleration(
            ego,
            requested_speed_mps,
            params,
            config->speed_gain,
            config->dt_s
        );
        // TODO 4:
        // Construct BicycleControl{steering, acceleration}.
        //
        // Pass it to the existing:
        // bicycleControlToCarlaAckermann()
        //
        // Store the resulting CarlaAckermannCommand.
        const auto command = vlm_planning::bicycleControlToCarlaAckermann(
            ego,
            vlm_planning::BicycleControl{steering, accel},
            params,
            config->dt_s
        );
        // TODO 5:
        // Copy the calculated Ackermann command
        // into *output:
        //
        // steer_rad_right
        // steer_speed_radps
        // speed_mps
        // acceleration_mps2
        output->steer_rad_right = command.steer_rad_right;
        output->steer_speed_radps = command.steer_speed_radps;
        // output->speed_mps = command.speed_mps;
        output->speed_mps = requested_speed_mps;
        output->acceleration_mps2 = command.acceleration_mps2;
        if(metrics.has_value()){
            output->cross_track_error_m = metrics->cross_track_error_m;
            output->remaining_distance_m = metrics->remaining_distance_m;
        }
        
    if (config->planner_shadow_enabled >= 1) {
        // Shadow planning must never replace or invalidate
        // the existing proven controller command.
        try {
            constexpr double nomial_steering_offset = 0.04;
            // When steering rate limit is enabled, use smaller steering variaations for more safety constrain
            const double steering_offset = config->steering_rate_radps > 0.0 ?
                std::min(nomial_steering_offset, 0.5* config->steering_rate_radps * config->dt_s) :
                nomial_steering_offset;
            constexpr double acceleration_offset = 0.5;
            constexpr std::size_t horizon_steps = 10;

            // TODO 1 concept: sample steering around
            // the existing Pure Pursuit command.
            const std::array<double, 3> steering_options{
                std::clamp(
                    steering - steering_offset,
                    -params.max_abs_steering_rad,
                    params.max_abs_steering_rad
                ),
                steering,
                std::clamp(
                    steering + steering_offset,
                    -params.max_abs_steering_rad,
                    params.max_abs_steering_rad
                )
            };

            // TODO 2 concept: sample acceleration around
            // the current longitudinal controller command.
            const std::array<double, 3> acceleration_options{
                std::clamp(
                    accel - acceleration_offset,
                    -params.max_braking_mps2,
                    params.max_acceleration_mps2
                ),
                accel,
                std::clamp(
                    accel + acceleration_offset,
                    -params.max_braking_mps2,
                    params.max_acceleration_mps2
                )
            };

            const auto candidates =
                vlm_planning::sampleControlGrid(
                    steering_options,
                    acceleration_options
                );

            // The objective is the forward route target,
            // including the P2.3C stopping-speed limit.
            vlm_planning::TrajectoryScoreConfig score{
                target.x_m,
                target.y_m,
                requested_speed_mps,
                1.0,  // Position weight
                2.0,  // Speed weight
                0.1   // Steering-effort weight
            };
            // Initial weight MUST TUNE LATER
            score.steering_change_weight = 20.0;

            score.steering_reference_rad = ego.steering_rad;

            // TODO 3 concept: reuse the planner you
            // implemented in P2.2.
            constexpr double route_corridor_half_width_m = 0.75;
            
            const auto result = vlm_planning::planMotion(
                ego,
                candidates,
                params,
                horizon_steps,
                config->dt_s,
                planner_obstacles,
                ego_collision_radius_m, // Illustrative ego collision radius
                score,
                vlm_planning::IntegrationMethod::Midpoint,
                reference,
                route_corridor_half_width_m
            );
            
            // P2.3D.5B.2 - Shadow-only obstacle decision.
            if (decision_out != nullptr && obstacle_count > 0) {

                // Nominal control is the existing Pure Pursuit
                // steering and longitudinal acceleration.
                const vlm_planning::BicycleControl nominal_control{
                    steering,
                    accel
                };

                // Predict the original controller's motion
                // using the SAME horizon as planMotion().
                const auto nominal_states =
                    vlm_planning::simulateBicycleTrajectory(
                        ego,
                        nominal_control,
                        params,
                        horizon_steps,
                        config->dt_s,
                        vlm_planning::IntegrationMethod::Midpoint
                    );

                const bool nominal_collides =
                    vlm_planning::trajectoryCollidesWithCircles(
                        nominal_states,
                        planner_obstacles,
                        ego_collision_radius_m
                    );

                const auto decision =
                    vlm_planning::decideObstacleResponse(
                        result,
                        nominal_collides
                    );

                switch (decision) {
                    case vlm_planning::ObstacleDecision::Continue:
                        *decision_out = 1;
                        break;

                    case vlm_planning::ObstacleDecision::Avoid:
                        *decision_out = 2;
                        break;

                    case vlm_planning::ObstacleDecision::StopRequested:
                        *decision_out = 3;
                        break;

                    default:
                        throw std::logic_error(
                            "Unknown obstacle decision"
                        );
                }
            }

            // TODO 4 concept: inspect the chosen candidate
            // without applying it to CARLA.
            if (result.selected_index.has_value()) {
                const auto index = *result.selected_index;

                const auto& selected =
                    result.evaluations.at(index).control;

                output->planner_shadow_status = 1;
                output->planner_selected_index =
                    static_cast<int>(index);

                // Planner steering is left-positive.
                // CARLA steering is right-positive.
                output->planner_steer_rad_right =
                    -selected.steering_rad;

                output->planner_acceleration_mps2 = selected.acceleration_mps2;
                // Logitudinal diagnostic
                const bool longitudinal_accepted = vlm_planning::longitudinalCommandRespectsTarget(
                    ego.speed_mps,
                    requested_speed_mps,
                    selected.acceleration_mps2,
                    config->dt_s
                );
                output->planner_longitudinal_status = longitudinal_accepted ? 1 : 2;
                if(config->planner_shadow_enabled == 2){
                    constexpr double max_steering_difference_rad = 0.04;
                    constexpr double stop_guard_margin_m = 5.0;
                    constexpr double max_active_cte_m = 0.5;
                    constexpr double min_target_speed_mps = 0.5;
                    // Require the current vehicle to be close to the reference route
                    const bool close_to_route = metrics.has_value() && std::abs(metrics->cross_track_error_m) <= max_active_cte_m;

                    // The planner can't act if it's near route-end
                    const bool far_from_stop = metrics.has_value() && metrics->remaining_distance_m > config->stop_buffer_m + stop_guard_margin_m;
                    const bool speed_allowed = requested_speed_mps >= min_target_speed_mps;

                    // The planner can't suddenly request steering far from the baseline controller
                    const bool steering_difference_allowed =
                        std::isfinite(output->planner_steer_rad_right) &&
                        std::abs(output->planner_steer_rad_right - output->steer_rad_right) <= max_steering_difference_rad + 1e-9;
                    if(close_to_route && far_from_stop && speed_allowed && steering_difference_allowed){
                        // Predict the steering choosen by the planner
                        const vlm_planning::BicycleControl guarded_control(
                            selected.steering_rad,
                            accel
                        );
                        const auto guarded_trajectory = vlm_planning::simulateBicycleTrajectory(
                            ego,
                            guarded_control,
                            params,
                            horizon_steps,
                            config->dt_s,
                            vlm_planning::IntegrationMethod::Midpoint
                        );
                        const bool inside_corridor = vlm_planning::trajectoryWithinRouteCorridor(
                            guarded_trajectory,
                            reference,
                            route_corridor_half_width_m
                        );
                        // Change only the steering command
                        if(inside_corridor){
                            output->steer_rad_right = output->planner_steer_rad_right;
                            output->planner_control_applied = 1;
                        }
                    }
                }   
            } else {
                output->planner_shadow_status = 2;
                output->planner_longitudinal_status = 3;
            }

        } catch (const std::exception& error) {
            // Shadow planning errors must not interrupt
            // the already working P2.3C vehicle controller.
            output->planner_shadow_status = 3;
            output->planner_longitudinal_status = 4;

            std::cerr
                << "[SHADOW PLANNER ERROR] "
                << error.what() << '\n';

        } catch (...) {
            output->planner_shadow_status = 3;
            output->planner_longitudinal_status = 4;
            std::cerr
                << "[SHADOW PLANNER ERROR] Unknown error\n";
        }
    }
    
        // P2.3D.5C.2 - Independent stopping-risk shadow assessment.
        if (risk_out != nullptr && obstacle_count > 0) {
        try {
            constexpr double safety_margin_m = 0.5;

            const auto assessment =
                vlm_planning::assessForwardObstacleStopping(
                    ego,
                    planner_obstacles,
                    ego_collision_radius_m,
                    config->approach_deceleration_mps2,
                    config->stop_response_time_s,
                    safety_margin_m
                );

            risk_out->has_clearance =
                assessment.clearance_m.has_value() ? 1 : 0;

            risk_out->clearance_m =
                assessment.clearance_m.value_or(0.0);

            risk_out->immediate_stop_distance_m =
                assessment.immediate_stop_distance_m;

            risk_out->required_stop_distance_m =
                assessment.required_stop_distance_m;

            switch (assessment.status) {
                case vlm_planning::ObstacleStoppingStatus::NoObstacleAhead:
                    risk_out->status = 1;
                    break;

                case vlm_planning::ObstacleStoppingStatus::Continue:
                    risk_out->status = 2;
                    break;

                case vlm_planning::ObstacleStoppingStatus::BrakeRequired:
                    risk_out->status = 3;
                    break;

                case vlm_planning::ObstacleStoppingStatus::InsufficientDistance:
                    risk_out->status = 4;
                    break;

                default:
                    throw std::logic_error(
                        "Unknown stopping-risk status"
                    );
            }

        } catch (const std::exception& error) {
            *risk_out = VlmCarlaStopRiskC{};
            risk_out->status = 5;

            std::cerr
                << "[STOP RISK ERROR] "
                << error.what() << '\n';

        } catch (...) {
            *risk_out = VlmCarlaStopRiskC{};
            risk_out->status = 5;

            std::cerr
                << "[STOP RISK ERROR] Unknown exception\n";
        }
    }


            return 0;
        } catch (const std::exception& e) {
            if (decision_out != nullptr && obstacle_count > 0) {
                *decision_out = 4;
            }
            std::cerr << "[C++ Bridge ERROR] "
                << e.what() << '\n';
            return 2;
        }  catch (...) {
            if (decision_out != nullptr && obstacle_count > 0) {
                *decision_out = 4;
            }
            std::cerr << "[C++ Bridge ERROR] Unknown exception\n";
        return 2;
    }
}


extern "C" int vlm_carla_longitudinal_supervisor_step(
    const VlmCarlaLongitudinalStateC* previous,
    const VlmCarlaLongitudinalInputC* input,
    const VlmCarlaLongitudinalConfigC* config,
    VlmCarlaLongitudinalStateC* next
) {
    if (next == nullptr) {
        return 2;
    }

    *next = VlmCarlaLongitudinalStateC{};

    if (previous == nullptr ||
        input == nullptr ||
        config == nullptr) {
        return 2;
    }

    // Treat C-style boolean flags strictly.
    if ((input->has_moved != 0 && input->has_moved != 1) ||
        (input->emergency_requested != 0 &&
         input->emergency_requested != 1)) {
        return 2;
    }

    try {
        const vlm_planning::LongitudinalSupervisorState
            previous_cpp{
                static_cast<vlm_planning::LongitudinalPhase>(
                    previous->phase
                ),
                previous->max_allowed_speed_mps
            };

        const vlm_planning::LongitudinalSupervisorInput
            input_cpp{
                input->actual_speed_mps,
                input->raw_target_speed_mps,
                input->remaining_distance_m,
                input->has_moved == 1,
                input->emergency_requested == 1
            };

        const vlm_planning::LongitudinalSupervisorConfig
            config_cpp{
                config->cruise_speed_mps,
                config->approach_entry_margin_mps,
                config->stop_buffer_m,
                config->stop_tolerance_m,
                config->capture_speed_mps,
                config->capture_target_speed_mps
            };

        // Reuse the existing FSM implementation.
        const auto result =
            vlm_planning::advanceLongitudinalSupervisor(
                previous_cpp,
                input_cpp,
                config_cpp
            );

        next->phase = static_cast<int>(result.phase);
        next->max_allowed_speed_mps =
            result.max_allowed_speed_mps;

        return 0;

    } catch (const std::exception& error) {
        std::cerr
            << "[LONGITUDINAL FSM ERROR] "
            << error.what() << '\n';
        return 2;

    } catch (...) {
        std::cerr
            << "[LONGITUDINAL FSM ERROR] Unknown error\n";
        return 2;
    }
}

extern "C" int vlm_carla_control_step(
    const VlmCarlaObservationC* observation,
    const VlmCarlaWaypointC* waypoints,
    size_t waypoint_count,
    const VlmCarlaConfigC* config,
    VlmCarlaAckermannC* output
) {
    return controlStepImpl(
        observation,
        waypoints,
        waypoint_count,
        config,
        nullptr,
        0,
        output,
        nullptr,
        nullptr
    );
}

extern "C" int vlm_carla_control_step_with_obstacles(
    const VlmCarlaObservationC* observation,
    const VlmCarlaWaypointC* waypoints,
    size_t waypoint_count,
    const VlmCarlaConfigC* config,
    const VlmCarlaObstacleC* obstacles,
    size_t obstacle_count,
    VlmCarlaAckermannC* output
) {
    return controlStepImpl(
        observation,
        waypoints,
        waypoint_count,
        config,
        obstacles,
        obstacle_count,
        output,
        nullptr,
        nullptr
    );
}


extern "C" int vlm_carla_control_step_with_obstacle_decision(
    const VlmCarlaObservationC* observation,
    const VlmCarlaWaypointC* waypoints,
    size_t waypoint_count,
    const VlmCarlaConfigC* config,
    const VlmCarlaObstacleC* obstacles,
    size_t obstacle_count,
    VlmCarlaAckermannC* output,
    int* decision_out
) {
    if (decision_out == nullptr) {
        return 2;
    }

    return controlStepImpl(
        observation,
        waypoints,
        waypoint_count,
        config,
        obstacles,
        obstacle_count,
        output,
        decision_out,
        nullptr
    );
}

extern "C" int vlm_carla_control_step_with_obstacle_decision_and_risk(
    const VlmCarlaObservationC* observation,
    const VlmCarlaWaypointC* waypoints,
    size_t waypoint_count,
    const VlmCarlaConfigC* config,
    const VlmCarlaObstacleC* obstacles,
    size_t obstacle_count,
    VlmCarlaAckermannC* output,
    int* decision_out,
    VlmCarlaStopRiskC* risk_out
) {
    if (decision_out == nullptr || risk_out == nullptr) {
        return 2;
    }

    return controlStepImpl(
        observation,
        waypoints,
        waypoint_count,
        config,
        obstacles,
        obstacle_count,
        output,
        decision_out,
        risk_out
    );
}



