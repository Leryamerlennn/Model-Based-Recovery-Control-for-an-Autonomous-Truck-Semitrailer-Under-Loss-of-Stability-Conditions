#include "controller/mppi_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace truck_model {

namespace {

constexpr double kAccelerationScale = 4.0;
constexpr double kSteeringRateChangeScale = 0.5;
// constexpr double kAccelerationChangeScale = 2.0 * kAccelerationScale;
constexpr double kAccelerationChangeScale = 0.5;

bool finite_state(const State& state) {
    for (double value : state.as_array()) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

void validate(const MppiConfig& config, const MppiCostWeights& weights,
              const MppiCostScales& scales) {
    if (config.horizon == 0 || config.samples == 0 || !(config.dt > 0.0) ||
        !(config.temperature > 0.0) || config.steering_rate_noise_std < 0.0 ||
        config.acceleration_noise_std < 0.0 ||
        !(config.max_acceleration_jerk > 0.0) || config.noise_knot_steps == 0 ||
        config.straightening_samples > config.samples) {
        throw std::invalid_argument("MPPI configuration has invalid dimensions or scales");
    }
    if (weights.tractor_yaw_rate < 0.0 || weights.articulation_angle < 0.0 ||
        weights.articulation_rate < 0.0 ||
        weights.control_effort < 0.0 || weights.steering_rate_change < 0.0 ||
        weights.acceleration_change < 0.0) {
        throw std::invalid_argument("MPPI cost weights must be non-negative");
    }
    if (!(scales.tractor_yaw_rate > 0.0) ||
        !(scales.articulation_angle > 0.0) ||
        !(scales.articulation_rate > 0.0) ||
        !std::isfinite(scales.tractor_yaw_rate) ||
        !std::isfinite(scales.articulation_angle) ||
        !std::isfinite(scales.articulation_rate)) {
        throw std::invalid_argument("MPPI state cost scales must be finite and positive");
    }
}

} // namespace

MppiController::MppiController(TruckModel model, MppiConfig config,
                               MppiCostWeights weights, MppiReference reference,
                               MppiCostScales scales)
    : model_(std::move(model)), config_(config), weights_(weights),
      reference_(reference), scales_(scales),
      nominal_controls_(config.horizon), sampled_controls_(config.horizon),
      sampled_states_(config.horizon + 1),
      sampled_deltas_(config.samples, std::vector<Control>(config.horizon)),
      costs_(config.samples), engine_(config.random_seed) {
    validate(config_, weights_, scales_);
}

Control MppiController::clamp_control(Control control) const noexcept {
    const auto& p = model_.parameters();
    control.steering_rate = std::clamp(control.steering_rate,
                                       -p.max_steering_rate, p.max_steering_rate);
    control.longitudinal_acceleration = std::clamp(
        control.longitudinal_acceleration, -p.max_braking_deceleration,
        p.max_acceleration);
    return control;
}

Control MppiController::clamp_control(Control control, Control previous) const noexcept {
    control = clamp_control(control);
    const double step = config_.max_acceleration_jerk * config_.dt;
    control.longitudinal_acceleration = std::clamp(
        control.longitudinal_acceleration,
        previous.longitudinal_acceleration - step,
        previous.longitudinal_acceleration + step);
    return control;
}

void MppiController::project_plan(std::vector<Control>& controls) const noexcept {
    Control previous = previous_control_;
    for (auto& control : controls) {
        control = clamp_control(control, previous);
        previous = control;
    }
}

double MppiController::state_cost(const State& state, const Control& control) const {
    const Diagnostics d = model_.evaluate(state, control);
    const double articulation_rate =
        state.yaw_rate_tractor - state.yaw_rate_trailer;
    const double yaw_rate_error =
        state.yaw_rate_tractor - reference_.tractor_yaw_rate;
    const double articulation_error =
        d.articulation_angle - reference_.articulation_angle;
    const double articulation_rate_error =
        articulation_rate - reference_.articulation_rate;
    const double normalized_yaw_rate_error =
        yaw_rate_error / scales_.tractor_yaw_rate;
    const double normalized_articulation_error =
        articulation_error / scales_.articulation_angle;
    const double normalized_articulation_rate_error =
        articulation_rate_error / scales_.articulation_rate;
    const double normalized_steering_rate =
        control.steering_rate / model_.parameters().max_steering_rate;
    const double normalized_acceleration =
        control.longitudinal_acceleration / kAccelerationScale;
    return weights_.tractor_yaw_rate *
            normalized_yaw_rate_error * normalized_yaw_rate_error +
        weights_.articulation_angle *
            normalized_articulation_error * normalized_articulation_error +
        weights_.articulation_rate *
            normalized_articulation_rate_error *
                normalized_articulation_rate_error +
        weights_.control_effort *
            (normalized_steering_rate * normalized_steering_rate +
             normalized_acceleration * normalized_acceleration);
}

double MppiController::control_change_cost(const Control& control,
                                           const Control& previous) const noexcept {
    const double normalized_steering_change =
        (control.steering_rate - previous.steering_rate) /
        kSteeringRateChangeScale;
    const double normalized_acceleration_change =
        (control.longitudinal_acceleration - previous.longitudinal_acceleration) /
        kAccelerationChangeScale;
    return weights_.steering_rate_change *
            normalized_steering_change * normalized_steering_change +
        weights_.acceleration_change *
            normalized_acceleration_change * normalized_acceleration_change;
}

double MppiController::trajectory_cost(const std::vector<State>& states,
                                       const std::vector<Control>& controls) const {
    double cost = 0.0;
    Control previous = previous_control_;
    for (std::size_t k = 0; k < controls.size(); ++k) {
        if (!finite_state(states[k + 1])) return std::numeric_limits<double>::infinity();
        cost += state_cost(states[k + 1], controls[k]) +
            control_change_cost(controls[k], previous);
        previous = controls[k];
    }
    return cost;
}

Control MppiController::compute(const State& current_state) {
    project_plan(nominal_controls_);
    // The previous call already removed the applied command. Compare both
    // remaining-horizon plans from the same current state and control history.
    model_.rollout(current_state, nominal_controls_.data(), config_.horizon,
                   config_.dt, sampled_states_.data());
    const double nominal_cost = trajectory_cost(sampled_states_, nominal_controls_);

    std::normal_distribution<double> steering_noise;
    std::normal_distribution<double> acceleration_noise;

    std::vector<Control> straightening_plan;
    if (config_.straightening_samples > 0) {
        straightening_plan = nominal_controls_;
        double angle = current_state.steering_angle;
        const double max_rate = model_.parameters().max_steering_rate;
        for (auto& control : straightening_plan) {
            control.steering_rate = std::clamp(-angle / config_.dt, -max_rate, max_rate);
            angle += control.steering_rate * config_.dt;
        }
    }

    for (std::size_t sample = 0; sample < config_.samples; ++sample) {
        const auto& center = sample < config_.samples - config_.straightening_samples
            ? nominal_controls_ : straightening_plan;
        const auto draw_noise = [&]() -> Control {
            return {config_.steering_rate_noise_std * steering_noise(engine_),
                    config_.acceleration_noise_std * acceleration_noise(engine_)};
        };
        std::size_t left_step = 0;
        std::size_t right_step = std::min(config_.noise_knot_steps, config_.horizon - 1);
        Control left_noise = draw_noise();
        Control right_noise = right_step > 0 ? draw_noise() : left_noise;
        for (std::size_t k = 0; k < config_.horizon; ++k) {
            if (k > right_step) {
                left_step = right_step;
                left_noise = right_noise;
                right_step += std::min(config_.noise_knot_steps,
                                       config_.horizon - 1 - right_step);
                right_noise = draw_noise();
            }
            const double alpha = right_step == left_step ? 0.0 :
                static_cast<double>(k - left_step) / (right_step - left_step);
            const Control raw_delta{
                (1.0 - alpha) * left_noise.steering_rate + alpha * right_noise.steering_rate,
                (1.0 - alpha) * left_noise.longitudinal_acceleration +
                    alpha * right_noise.longitudinal_acceleration};
            sampled_controls_[k] = clamp_control({
                center[k].steering_rate + raw_delta.steering_rate,
                center[k].longitudinal_acceleration + raw_delta.longitudinal_acceleration},
                k == 0 ? previous_control_ : sampled_controls_[k - 1]);
            // Keep the effective, bounded perturbation.  This prevents a clipped
            // candidate from pulling the nominal plan beyond its actuator limits.
            sampled_deltas_[sample][k] = {
                sampled_controls_[k].steering_rate - nominal_controls_[k].steering_rate,
                sampled_controls_[k].longitudinal_acceleration -
                    nominal_controls_[k].longitudinal_acceleration};
        }
        model_.rollout(current_state, sampled_controls_.data(), config_.horizon,
                       config_.dt, sampled_states_.data());
        costs_[sample] = trajectory_cost(sampled_states_, sampled_controls_);
    }

    const double minimum_cost = *std::min_element(costs_.begin(), costs_.end());
    last_best_cost_ = minimum_cost;
    if (!std::isfinite(minimum_cost)) {
        throw std::runtime_error("all MPPI sampled trajectories are invalid");
    }

    double finite_cost_sum = 0.0;
    std::size_t finite_cost_count = 0;
    for (double cost : costs_) {
        if (std::isfinite(cost)) {
            finite_cost_sum += cost;
            ++finite_cost_count;
        }
    }
    const double mean_cost =
        finite_cost_sum / static_cast<double>(finite_cost_count);

    std::vector<double> normalized_weights(config_.samples);
    double weight_sum = 0.0;
    for (std::size_t sample = 0; sample < config_.samples; ++sample) {
        normalized_weights[sample] = std::isfinite(costs_[sample])
            ? std::exp(-(costs_[sample] - minimum_cost) / config_.temperature)
            : 0.0;
        weight_sum += normalized_weights[sample];
    }
    if (!(weight_sum > 0.0) || !std::isfinite(weight_sum)) {
        throw std::runtime_error("MPPI could not normalize trajectory weights");
    }

    for (std::size_t sample = 0; sample < config_.samples; ++sample) {
        normalized_weights[sample] /= weight_sum;
    }

    double sum_squared_weights = 0.0;
    double maximum_weight = 0.0;
    for (double weight : normalized_weights) {
        sum_squared_weights += weight * weight;
        maximum_weight = std::max(maximum_weight, weight);
    }
    last_diagnostics_ = {
        1.0 / sum_squared_weights,
        minimum_cost,
        mean_cost,
        maximum_weight,
        mean_cost - minimum_cost
    };

    for (std::size_t k = 0; k < config_.horizon; ++k) {
        Control update{};
        for (std::size_t sample = 0; sample < config_.samples; ++sample) {
            update.steering_rate +=
                normalized_weights[sample] * sampled_deltas_[sample][k].steering_rate;
            update.longitudinal_acceleration += normalized_weights[sample] *
                sampled_deltas_[sample][k].longitudinal_acceleration;
        }
        sampled_controls_[k] = clamp_control({
            nominal_controls_[k].steering_rate + update.steering_rate,
            nominal_controls_[k].longitudinal_acceleration +
                update.longitudinal_acceleration},
            k == 0 ? previous_control_ : sampled_controls_[k - 1]);
    }

    // A weighted average of controls need not improve a nonlinear rollout.
    // Keep the nominal plan intact until the candidate has been evaluated.
    model_.rollout(current_state, sampled_controls_.data(), config_.horizon,
                   config_.dt, sampled_states_.data());
    const double candidate_cost = trajectory_cost(sampled_states_, sampled_controls_);
    const bool accept_update = std::isfinite(candidate_cost) &&
        (!std::isfinite(nominal_cost) || candidate_cost < nominal_cost);
    if (accept_update) {
        nominal_controls_.swap(sampled_controls_);
    } else if (!std::isfinite(nominal_cost)) {
        throw std::runtime_error("both MPPI nominal and updated plans are invalid");
    }
    last_diagnostics_.nominal_cost = nominal_cost;
    last_diagnostics_.candidate_cost = candidate_cost;
    last_diagnostics_.selected_cost = accept_update ? candidate_cost : nominal_cost;
    last_diagnostics_.update_accepted = accept_update;

    const Control command = nominal_controls_.front();
    previous_control_ = command;
    shift_warm_start();
    return command;
}

void MppiController::shift_warm_start() {
    std::move(nominal_controls_.begin() + 1, nominal_controls_.end(),
              nominal_controls_.begin());
    nominal_controls_.back() = {};
    // Append a feasible return toward zero, not an instantaneous acceleration jump.
    project_plan(nominal_controls_);
}

void MppiController::reset(Control fill) {
    const Control bounded_fill = clamp_control(fill);
    std::fill(nominal_controls_.begin(), nominal_controls_.end(), bounded_fill);
    previous_control_ = bounded_fill;
    last_best_cost_ = 0.0;
    last_diagnostics_ = {};
}

void MppiController::set_previous_control(Control control) noexcept {
    previous_control_ = clamp_control(control);
    project_plan(nominal_controls_);
}

} // namespace truck_model
