
#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "vlm_planning/dynamics/bicycle_model.h"

namespace vlm_planning {

// Select a forward waypoint for Pure Pursuit.
// Returns an index into the original trajectory.
[[nodiscard]]
std::optional<std::size_t> selectLookaheadWaypoint(
    std::span<const BicycleState> trajectory,
    const BicycleState& ego_state,
    double lookahead_distance_m
);

// Calculate a bounded longitudinal acceleration.
// speed_gain has units 1/s.
[[nodiscard]]
double computeLongitudinalAcceleration(
    const BicycleState& ego_state,
    double target_speed_mps,
    const BicycleParams& params,
    double speed_gain,
    double dt_s
);

enum class TrackingStatus {
    CompletedHorizon,
    NoForwardWaypoint
};

struct ClosedLoopTrackingResult {
    std::vector<BicycleState> states{};
    std::vector<BicycleControl> controls{};

    TrackingStatus status{
        TrackingStatus::NoForwardWaypoint
    };
};

[[nodiscard]]
ClosedLoopTrackingResult simulateClosedLoopTracking(
    const BicycleState& initial_state,
    std::span<const BicycleState> reference_path,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    double lookahead_distance_m,
    double speed_gain,
    IntegrationMethod method = IntegrationMethod::Midpoint
);

struct PathTrackingMetrics {
    // Positive = left of path in planner coordinates.
    double cross_track_error_m{};

    // Arc length from closest route projection
    // to the final reference waypoint.
    double remaining_distance_m{};
};

[[nodiscard]]
PathTrackingMetrics computePathTrackingMetrics(
    std::span<const BicycleState> reference_path,
    const BicycleState& ego_state
);

[[nodiscard]]
double computeStopApproachSpeedLimit(
    double remaining_distance_m,
    double cruise_speed_mps,
    double approach_deceleration_mps2,
    double stop_buffer_m
);

[[nodiscard]]
double computeStopBufferWithResponseDelay(
    double stop_buffer_m,
    double current_speed_mps,
    double response_time_s
);

[[nodiscard]]
bool longitudinalCommandRespectsTarget(
    double current_speed_mps,
    double target_speed_mps,
    double proposed_acceleration_mps2,
    double dt_s
);

enum class LongitudinalPhase {
    Cruise,
    StopApproach,
    StopHold,
    EmergencyBrake
};

struct LongitudinalSupervisorConfig {
    double cruise_speed_mps{2.5};
    double approach_entry_margin_mps{0.05};

    double stop_buffer_m{5.0};
    double stop_tolerance_m{0.5};

    double capture_speed_mps{0.05};
    double capture_target_speed_mps{0.5};
};

struct LongitudinalSupervisorInput {
    double actual_speed_mps{};
    double raw_target_speed_mps{};
    double remaining_distance_m{};

    bool has_moved{};
    bool emergency_requested{};
};

struct LongitudinalSupervisorState {
    LongitudinalPhase phase{
        LongitudinalPhase::Cruise
    };

    double max_allowed_speed_mps{0.0};
};

[[nodiscard]]
LongitudinalSupervisorState advanceLongitudinalSupervisor(
    const LongitudinalSupervisorState& state,
    const LongitudinalSupervisorInput& input,
    const LongitudinalSupervisorConfig& config
);

} // namespace vlm_planning