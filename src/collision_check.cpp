
#include "vlm_planning/safety/collision_check.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <limits>
namespace vlm_planning {

namespace {

bool segmentOverlapsCircle(
    const BicycleState& a,
    const BicycleState& b,
    const CircleObstacle& obstacle,
    double ego_radius_m
) {
    const double dx = b.x_m - a.x_m;
    const double dy = b.y_m - a.y_m;

    const double length_squared =
        dx * dx + dy * dy;

    double t = 0.0;

    if (length_squared > 0.0) {
        // TODO 1:
        // Calculate the projection parameter:
        // ((obstacle.x_m - a.x_m) * dx
        //  + (obstacle.y_m - a.y_m) * dy)
        // / length_squared
        double t_raw = ((obstacle.x_m - a.x_m) * dx + (obstacle.y_m - a.y_m) * dy) /
            length_squared;
        // TODO 2:
        // Clamp the projection to [0.0, 1.0]
        // using std::clamp().
        // Store the result in t.
        t = std::clamp(t_raw, 0.0, 1.0);
    }

    // TODO 3:
    // Calculate the closest point:
    // closest_x = a.x_m + t * dx
    // closest_y = a.y_m + t * dy
    const double closest_x = a.x_m + t * dx;
    const double closest_y = a.y_m + t * dy;
    const double diff_x = closest_x - obstacle.x_m;
    const double diff_y = closest_y - obstacle.y_m;
    // TODO 4:
    // Calculate squared distance from closest point
    // to obstacle center.
    //
    // Calculate combined radius:
    // ego_radius_m + obstacle.radius_m
    //
    // Return true when:
    // distance_squared <= combined_radius * combined_radius
    const double distance_squared = diff_x * diff_x + diff_y * diff_y;
    const double combined_radius = ego_radius_m + obstacle.radius_m;
    if(distance_squared <= combined_radius * combined_radius){
        return true;
    }
    return false;
}

} // anonymous namespace

bool trajectoryCollidesWithCircles(
    std::span<const BicycleState> states,
    std::span<const CircleObstacle> obstacles,
    double ego_radius_m
) {
    if (!std::isfinite(ego_radius_m) ||
        ego_radius_m <= 0.0) {
        throw std::invalid_argument("Invalid ego radius");
    }

    if (states.empty()) {
        throw std::invalid_argument("Empty trajectory");
    }

    for (const BicycleState& state : states) {
        if (!std::isfinite(state.x_m) ||
            !std::isfinite(state.y_m)) {
            throw std::invalid_argument(
                "Invalid trajectory position"
            );
        }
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

    // TODO 5:
    // For every obstacle:
    //   - If states.size() == 1:
    //       Test the segment from states.front()
    //       to itself.
    //
    //   - Otherwise:
    //       Iterate through consecutive states:
    //       states[i - 1] -> states[i]
    //
    //   - Call segmentOverlapsCircle().
    //   - Return true immediately when a collision is found.

    // No collisions found.
    for(const auto& obstacle : obstacles){
        if(states.size() == 1){
            if(segmentOverlapsCircle(states.front(), states.front(), obstacle, ego_radius_m)){
                return true;
            };
        }
        else{
            for(std::size_t i = 1; i <states.size(); ++i){
                if(segmentOverlapsCircle(
                    states[i-1],
                    states[i],
                    obstacle,
                    ego_radius_m
                )){
                    return true;
                };
            }
        }
    }
    return false;
}

bool trajectoryWithinRouteCorridor(
    std::span<const BicycleState> trajectory,
    std::span<const BicycleState> reference_path,
    double max_center_offset_m
) {
    if (trajectory.empty() ||
        reference_path.size() < 2 ||
        !std::isfinite(max_center_offset_m) ||
        max_center_offset_m <= 0.0) {
        throw std::invalid_argument(
            "Invalid route corridor configuration"
        );
    }

    // TODO 1:
    // Validate every trajectory and reference
    // point's x_m and y_m using std::isfinite().
    for (const auto& candidate : reference_path){
        if(!std::isfinite(candidate.x_m) || !std::isfinite(candidate.y_m)){
            throw std::invalid_argument("Invalid point");
        }
    }
    // TODO 2:
    // Verify that at least one reference segment
    // has nonzero length.
    // Reject nonfinite segment lengths.
    bool has_valid_segment = false;
    for(std::size_t i = 0; i + 1 < reference_path.size(); ++i){
        const double dx = reference_path[i+1].x_m - reference_path[i].x_m;
        const double dy = reference_path[i+1].y_m - reference_path[i].y_m;

        const double length = std::hypot(dx, dy);
        if(!std::isfinite(length)){
            throw std::invalid_argument("Invalid segment length");
        }
        if (length > 0.0){
            has_valid_segment = true;
        }
    }
    if(!has_valid_segment){
        throw std::invalid_argument("Reference path has no usable segment");
    }
    for (const BicycleState& state : trajectory) {
        double minimum_distance =
            std::numeric_limits<double>::infinity();

        for (std::size_t i = 0;
             i + 1 < reference_path.size();
             ++i) {

            const auto& a = reference_path[i];
            const auto& b = reference_path[i + 1];

            const double dx = b.x_m - a.x_m;
            const double dy = b.y_m - a.y_m;

            const double length_squared =
                dx * dx + dy * dy;

            if (length_squared == 0.0) {
                continue;
            }

            // TODO 3:
            // Compute projection fraction t.
            //
            // rx = state.x_m - a.x_m
            // ry = state.y_m - a.y_m
            //
            // t = clamp(
            //   (rx*dx + ry*dy) / length_squared,
            //   0.0, 1.0
            // )
            const double rx = state.x_m - a.x_m;
            const double ry = state.y_m - a.y_m;
            const double t = std::clamp((rx * dx + ry * dy) / length_squared, 0.0, 1.0); 
            // TODO 4:
            // Compute closest point Q on segment.
            //
            // qx = a.x_m + t*dx
            // qy = a.y_m + t*dy
            //
            // distance = hypot(
            //   state.x_m - qx,
            //   state.y_m - qy
            // )
            //
            // Reject nonfinite results.
            // Update minimum_distance.
            const double qx = a.x_m + t * dx;
            const double qy = a.y_m + t * dy;
            const double distance = std::hypot(state.x_m - qx, state.y_m - qy);
            if(!std::isfinite(distance)){
                throw std::invalid_argument("Distance must be finite");
            }
            minimum_distance = std::min(minimum_distance, distance);
        }

        // TODO 5:
        // If minimum_distance exceeds
        // max_center_offset_m, return false.
        if(minimum_distance > max_center_offset_m){
            return false;
        }
    }

    return true;
}

} // namespace vlm_planning
