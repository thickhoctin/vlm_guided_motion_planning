
#include "vlm_planning/adapters/carla/carla_bridge.h"
#include "vlm_planning/planning/control_sampling.h"
#include "vlm_planning/planning/planner.h"
#include "vlm_planning/adapters/carla/carla_adapter.h"
#include "vlm_planning/control/pure_pursuit.h"
#include "vlm_planning/control/trajectory_tracking.h"

#include <cmath>
#include <stdexcept>
#include <vector>
#include <exception>
#include <iostream>
#include <algorithm>


extern "C" int vlm_carla_control_step(
    const VlmCarlaObservationC* observation,
    const VlmCarlaWaypointC* waypoints,
    size_t waypoint_count,
    const VlmCarlaConfigC* config,
    VlmCarlaAckermannC* output
) {
    if (output == nullptr) {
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

        if (config->planner_shadow_enabled != 0 &&
            config->planner_shadow_enabled != 1) {
            throw std::invalid_argument(
                "Invalid planner shadow mode"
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
            requested_speed_mps = vlm_planning::computeStopApproachSpeedLimit(
            metrics->remaining_distance_m,
            target.speed_mps,
            config->approach_deceleration_mps2,
            config->stop_buffer_m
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
        
if (config->planner_shadow_enabled == 1) {
    // Shadow planning must never replace or invalidate
    // the existing proven controller command.
    try {
        constexpr double steering_offset = 0.04;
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
        const vlm_planning::TrajectoryScoreConfig score{
            target.x_m,
            target.y_m,
            requested_speed_mps,
            1.0,  // Position weight
            2.0,  // Speed weight
            0.1   // Steering-effort weight
        };

        // TODO 3 concept: reuse the planner you
        // implemented in P2.2.
        constexpr double route_corridor_half_width_m = 0.75;
        const auto result = vlm_planning::planMotion(
            ego,
            candidates,
            params,
            horizon_steps,
            config->dt_s,
            std::span<const vlm_planning::CircleObstacle>{},
            1.0, // Illustrative ego collision radius
            score,
            vlm_planning::IntegrationMethod::Midpoint,
            reference,
            route_corridor_half_width_m
        );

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

            output->planner_acceleration_mps2 =
                selected.acceleration_mps2;
        } else {
            output->planner_shadow_status = 2;
        }

    } catch (const std::exception& error) {
        // Shadow planning errors must not interrupt
        // the already working P2.3C vehicle controller.
        output->planner_shadow_status = 3;

        std::cerr
            << "[SHADOW PLANNER ERROR] "
            << error.what() << '\n';

    } catch (...) {
        output->planner_shadow_status = 3;
        std::cerr
            << "[SHADOW PLANNER ERROR] Unknown error\n";
    }
}

        return 0;

    } catch (const std::exception& e) {
        std::cerr << "[C++ Bridge ERROR] "
              << e.what() << '\n';
        return 2;
    }  catch (...) {
        std::cerr << "[C++ Bridge ERROR] Unknown exception\n";
    return 2;
}
}
