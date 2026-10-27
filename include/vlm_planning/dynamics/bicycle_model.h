
#pragma once
#include <cstddef>
#include <vector>
#include <array>
#include <cmath>
#include <exception>
#include <iostream>
#include <span>
#include <string_view>
#include <span>
#include <optional>

namespace vlm_planning {

enum class IntegrationMethod {
    Euler,
    Midpoint
};

struct BicycleState {
    double x_m{};
    double y_m{};
    double yaw_rad{};
    double speed_mps{};
    double steering_rad{0.0};
};

struct BicycleControl {
    double steering_rad{};
    double acceleration_mps2{};
};

struct BicycleParams {
    double wheelbase_m{};

    // Illustrative control limits.
    double max_abs_steering_rad{0.6};
    double max_acceleration_mps2{3.0};
    double max_braking_mps2{6.0};
    double max_speed_mps{30.0};
    std::optional<double> max_steering_rate_radps{};
};

[[nodiscard]]
BicycleState stepBicycleEuler(
    const BicycleState& state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
);

[[nodiscard]]
std::vector<BicycleState> simulateBicycleTrajectory(
    const BicycleState& initial_state,
    const BicycleControl& control,
    const BicycleParams& params,
    std::size_t steps,
    double dt_s,
    IntegrationMethod method = IntegrationMethod::Euler
);

[[nodiscard]]
BicycleState stepBicycleMidpoint(
    const BicycleState& state,
    const BicycleControl& control,
    const BicycleParams& params,
    double dt_s
);

[[nodiscard]]
std::vector<BicycleState> simulateBicycleTrajectory(
    const BicycleState& initial_state,
    std::span<const BicycleControl> controls,
    const BicycleParams& params,
    double dt_s,
    IntegrationMethod method = IntegrationMethod::Euler
);


} // namespace vlm_planning
