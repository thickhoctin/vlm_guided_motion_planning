
#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Plain C-compatible data structures.
// All coordinates in these structures use CARLA conventions.

typedef struct {
    double x_m;
    double y_m;
    double yaw_deg;
    double velocity_x_mps;
    double velocity_y_mps;
    double steering_rad_right;
} VlmCarlaObservationC;

typedef struct {
    double x_m;
    double y_m;
    double speed_mps;
} VlmCarlaWaypointC;

typedef struct {
    double rear_axle_offset_m;
    double wheelbase_m;
    double max_abs_steering_rad;
    double max_acceleration_mps2;
    double max_braking_mps2;
    double max_speed_mps;

    // Zero disables steering-rate limiting for initial testing.
    double steering_rate_radps;

    double lookahead_distance_m;
    double speed_gain;
    double dt_s;
    double stop_buffer_m;
    double approach_deceleration_mps2;
} VlmCarlaConfigC;

typedef struct {
    double steer_rad_right;
    double steer_speed_radps;
    double speed_mps;
    double acceleration_mps2;
    double cross_track_error_m;
    double remaining_distance_m;
} VlmCarlaAckermannC;

// Return codes:
// 0 = Success
// 1 = No forward waypoint
// 2 = Invalid input or controller failure
//
// On failure, output is zero-initialized when nonnull.
int vlm_carla_control_step(
    const VlmCarlaObservationC* observation,
    const VlmCarlaWaypointC* waypoints,
    size_t waypoint_count,
    const VlmCarlaConfigC* config,
    VlmCarlaAckermannC* output
);

#ifdef __cplusplus
}
#endif
