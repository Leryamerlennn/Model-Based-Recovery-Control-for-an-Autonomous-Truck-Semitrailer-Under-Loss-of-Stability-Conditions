#pragma once

#include "truck_model/truck_model.hpp"

#include <algorithm>

namespace powered_turn {

constexpr double turn_start = 30.0;
constexpr double traction_start = 33.0;
constexpr double handoff = 35.0;

inline truck_model::Control command(const truck_model::State& state, double time,
                                    double dt, const truck_model::Parameters& p) {
    const double target_angle = time < turn_start ? 0.0 : 0.07;
    const double rate = std::clamp((target_angle - state.steering_angle) / dt,
                                   -p.max_steering_rate, p.max_steering_rate);
    const double acceleration = time < traction_start
        ? std::clamp(7.0 - state.vx, -p.max_braking_deceleration, p.max_acceleration)
        : 2.0;
    return {rate, acceleration};
}

} // namespace powered_turn
