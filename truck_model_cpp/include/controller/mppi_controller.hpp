#pragma once

#include "truck_model/truck_model.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

namespace truck_model {

// Parameters of the finite-horizon sampling problem.  They deliberately live
// outside Parameters: they tune the controller, not the vehicle model.
struct MppiConfig {
    std::size_t horizon{100};
    std::size_t samples{1000};
    double dt{0.02};
    double temperature{10.0};
    double steering_rate_noise_std{0.10};
    double acceleration_noise_std{0.50};
    std::uint64_t random_seed{1};
    // Bound on commanded acceleration changes; infinity disables the bound.
    double max_acceleration_jerk{std::numeric_limits<double>::infinity()}; // m/s^3
    // Linear noise interpolation; 1 preserves independent noise at every step.
    // Knot interval in seconds = noise_knot_steps * dt; final step is also a knot.
    std::size_t noise_knot_steps{1};
    // Bound on commanded front road-wheel steering acceleration (rad/s^2).
    double max_steering_acceleration{std::numeric_limits<double>::infinity()};
    // Part of the existing sample budget centered on returning the wheel angle
    // to zero. Longitudinal commands still sample around the nominal plan.
    std::size_t straightening_samples{0};
};

struct MppiReference {
    double tractor_yaw_rate{};
    double articulation_angle{};
    double articulation_rate{};
};

struct MppiCostScales {
    double tractor_yaw_rate{0.3};  // rad/s
    double articulation_angle{0.1}; // rad
    double articulation_rate{0.4}; // rad/s
};

// Stage cost for skid recovery:
// w1*((r1-r1_ref)/s_r)^2 + w2*((eta-eta_ref)/s_eta)^2
// + w3*((eta_dot-eta_dot_ref)/s_eta_dot)^2
// + w4*((steering_rate/max_steering_rate)^2 + (a_x/4 m/s^2)^2)
// + w_delta_steer*((steering_rate[k]-steering_rate[k-1])/0.5 rad/s)^2
// + w_delta_a*((a_x[k]-a_x[k-1])/0.5 m/s^2)^2.
struct MppiCostWeights {
    double tractor_yaw_rate{1.0};
    double articulation_angle{1.0};
    double articulation_rate{1.0};
    double control_effort{0.1};
    double steering_rate_change{0.1};
    double acceleration_change{0.1};
};

struct MppiDiagnostics {
    double effective_sample_size{};
    double minimum_cost{};
    double mean_cost{};
    double maximum_weight{};
    double mean_minimum_cost_gap{};
    // Costs of full plans before issuing a command and shifting the horizon.
    // minimum_cost above remains the minimum among random samples only.
    double nominal_cost{};
    double candidate_cost{};
    double selected_cost{};
    bool update_accepted{};
};

// A minimal sampled MPPI controller.  It owns a warm-start control sequence;
// compute() accepts only finite, strictly improving updates and returns the
// selected plan's first control. Ties retain the existing plan.
class MppiController {
public:
    MppiController(TruckModel model, MppiConfig config = {},
                   MppiCostWeights weights = {}, MppiReference reference = {},
                   MppiCostScales scales = {});

    [[nodiscard]] Control compute(const State& current_state);
    void reset(Control fill = {});
    void set_previous_control(Control control) noexcept;
    void set_reference(MppiReference reference) noexcept { reference_ = reference; }
    [[nodiscard]] const MppiReference& reference() const noexcept { return reference_; }

    [[nodiscard]] const std::vector<Control>& nominal_controls() const noexcept {
        return nominal_controls_;
    }
    [[nodiscard]] double last_best_cost() const noexcept { return last_best_cost_; }
    [[nodiscard]] const MppiDiagnostics& last_diagnostics() const noexcept {
        return last_diagnostics_;
    }

private:
    [[nodiscard]] Control clamp_control(Control control) const noexcept;
    [[nodiscard]] Control clamp_control(Control control, Control previous) const noexcept;
    void project_plan(std::vector<Control>& controls) const noexcept;
    [[nodiscard]] double state_cost(const State& state, const Control& control) const;
    [[nodiscard]] double control_change_cost(const Control& control,
                                             const Control& previous) const noexcept;
    [[nodiscard]] double trajectory_cost(const std::vector<State>& states,
                                         const std::vector<Control>& controls) const;
    void shift_warm_start();

    TruckModel model_;
    MppiConfig config_;
    MppiCostWeights weights_;
    MppiReference reference_;
    MppiCostScales scales_;
    Control previous_control_{};
    std::vector<Control> nominal_controls_;
    std::vector<Control> sampled_controls_;
    std::vector<State> sampled_states_;
    std::vector<std::vector<Control>> sampled_deltas_;
    std::vector<double> costs_;
    double last_best_cost_{};
    MppiDiagnostics last_diagnostics_{};
    std::mt19937_64 engine_;
};

} // namespace truck_model
