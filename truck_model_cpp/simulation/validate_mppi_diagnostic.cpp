#include "controller/mppi_controller.hpp"
#include "powered_turn.hpp"
#include "truck_model/truck_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.02;
constexpr double kDuration = 40.0;
constexpr double kTargetSpeed = 7.0;
constexpr double kDoubletStart = 30.0;
constexpr double kDoubletAmplitude = 0.20; // rad
constexpr double kMaxSteeringRate = 18.0 * kPi / 180.0; // 18 deg/s, front road wheels
constexpr double kMaxAbsAcceleration = 4.0; // m/s^2
constexpr double kMaxAccelerationJerk = 2.0; // m/s^3 during recovery
constexpr double kAirDensity = 1.225; // kg/m^3
constexpr double kDragCoefficient = 0.7;
constexpr double kFrontalArea = 10.0; // m^2
constexpr double kRollingResistanceCoefficient = 0.006;
constexpr double kRollingResistanceSmoothingSpeed = 0.1; // m/s
// Round each travel time up to whole simulation steps. The reversal travels
// twice the amplitude; all variants finish the same scripted maneuver first.
constexpr std::size_t steering_travel_steps(double distance) {
    const double steps = distance / (kMaxSteeringRate * kDt);
    const auto whole_steps = static_cast<std::size_t>(steps);
    return whole_steps + (static_cast<double>(whole_steps) < steps ? 1 : 0);
}
constexpr std::size_t kFirstTurnSteps = steering_travel_steps(kDoubletAmplitude);
constexpr std::size_t kReversalSteps = steering_travel_steps(2.0 * kDoubletAmplitude);
constexpr std::size_t kStraighteningSteps = steering_travel_steps(kDoubletAmplitude);
constexpr double kSwitchToLeft = kDoubletStart + kFirstTurnSteps * kDt;
constexpr double kStraightenStart =
    kDoubletStart + (kFirstTurnSteps + kReversalSteps) * kDt;
constexpr double kControllerStart =
    kDoubletStart + (kFirstTurnSteps + kReversalSteps + kStraighteningSteps) * kDt;
constexpr std::size_t kSteps = static_cast<std::size_t>(kDuration / kDt);

enum class Algorithm { uncontrolled, stabilizer, mppi_steering, mppi_full };

const char* algorithm_name(Algorithm algorithm) {
    switch (algorithm) {
    case Algorithm::uncontrolled: return "uncontrolled";
    case Algorithm::stabilizer: return "stabilizer";
    case Algorithm::mppi_steering: return "mppi_steering";
    case Algorithm::mppi_full: return "mppi_full";
    }
    return "unknown";
}

const char* phase_name(double time, double controller_start, bool powered) {
    if (powered) {
        if (time < powered_turn::turn_start) return "acceleration";
        if (time < powered_turn::traction_start) return "turn";
        if (time < powered_turn::handoff) return "traction";
        return "recovery";
    }
    if (time < kDoubletStart) return "acceleration";
    if (time < kSwitchToLeft) return "doublet_right";
    if (time < kStraightenStart) return "doublet_left";
    if (time < controller_start) return "straighten";
    return "recovery";
}

double clamp(double value, double low, double high) {
    return std::max(low, std::min(value, high));
}

bool finite_state(const truck_model::State& state) {
    for (double value : state.as_array()) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

double speed_control(const truck_model::State& state) {
    return clamp(kTargetSpeed - state.vx,
                 -kMaxAbsAcceleration, kMaxAbsAcceleration);
}

truck_model::Control track_steering_angle(const truck_model::State& state,
                                          double target_angle) {
    return {
        clamp((target_angle - state.steering_angle) / kDt,
              -kMaxSteeringRate, kMaxSteeringRate),
        speed_control(state)
    };
}

truck_model::Control scripted_control(const truck_model::State& state, double time) {
    if (time < kDoubletStart) return track_steering_angle(state, 0.0);
    if (time < kSwitchToLeft)
        return track_steering_angle(state, -kDoubletAmplitude);
    if (time < kStraightenStart)
        return track_steering_angle(state, kDoubletAmplitude);
    return track_steering_angle(state, 0.0);
}

truck_model::Control stabilizing_control(const truck_model::State& state) {
    const double eta = state.psi_tractor - state.psi_trailer;
    const double eta_dot = state.yaw_rate_tractor - state.yaw_rate_trailer;
    const double steering_rate =
        -1.8 * state.steering_angle - 0.75 * state.yaw_rate_tractor
        - 0.45 * eta_dot - 0.65 * eta - 0.08 * state.vy;
    return {clamp(steering_rate, -kMaxSteeringRate, kMaxSteeringRate), 0.0};
}

std::unique_ptr<truck_model::MppiController> make_mppi(
    const truck_model::Parameters& parameters, Algorithm algorithm,
    std::size_t samples, std::size_t straightening_samples) {
    if (algorithm != Algorithm::mppi_steering && algorithm != Algorithm::mppi_full) {
        return nullptr;
    }

    truck_model::MppiConfig config;
    config.dt = kDt;
    config.noise_knot_steps = 5; // 0.1 s between noise knots at dt = 0.02 s
    config.horizon = 100;
    config.samples = samples;
    config.straightening_samples = straightening_samples;
    config.temperature = 100.0;
    config.steering_rate_noise_std = 0.105;
    config.acceleration_noise_std = algorithm == Algorithm::mppi_full ? 1.2 : 0.0;
    config.random_seed = algorithm == Algorithm::mppi_full ? 42 : 41;
    // With zero acceleration noise, the projected zero plan releases the throttle.
    config.max_acceleration_jerk = kMaxAccelerationJerk;

    truck_model::MppiCostWeights weights;
    weights.tractor_yaw_rate = 1.0;    // w1
    weights.articulation_angle = 1.0; // w2
    weights.articulation_rate = 1.0;   // w3
    // Diagnostic ablation: score state errors only, without control penalties.
    weights.control_effort = 0.0;      // w4
    weights.steering_rate_change = 0.0; // w_delta_steer
    weights.acceleration_change = 0.0;  // w_delta_a

    // Straight-line reference: r1_ref = eta_ref = eta_dot_ref = 0.
    const truck_model::MppiReference reference{0.0, 0.0, 0.0};
    const truck_model::MppiCostScales scales{
        0.3, // s_r, rad/s
        0.1, // s_eta, rad
        0.4  // s_eta_dot, rad/s
    };
    return std::make_unique<truck_model::MppiController>(
        truck_model::TruckModel(parameters), config, weights, reference, scales);
}

void run_episode(Algorithm algorithm, std::size_t samples, std::size_t straightening_samples,
                 double controller_start, bool powered,
                 std::ofstream& trajectory) {
    const bool straight = controller_start == 0.0;
    truck_model::Parameters parameters;
    parameters.friction_coefficient = 0.2;
    parameters.max_steering_rate = kMaxSteeringRate;
    parameters.max_acceleration = kMaxAbsAcceleration;
    parameters.max_braking_deceleration = kMaxAbsAcceleration;
    parameters.air_density = kAirDensity;
    parameters.drag_coefficient = kDragCoefficient;
    parameters.frontal_area = kFrontalArea;
    parameters.rolling_resistance_coefficient =
        kRollingResistanceCoefficient;
    parameters.rolling_resistance_smoothing_speed =
        kRollingResistanceSmoothingSpeed;

    truck_model::TruckModel plant(parameters);
    auto mppi = make_mppi(parameters, algorithm, samples, straightening_samples);
    truck_model::State state{};
    truck_model::Control previous_control{};
    if (straight) {
        for (std::size_t k = 0; k * kDt < kDoubletStart; ++k) {
            previous_control = track_steering_angle(state, 0.0);
            state = plant.step(state, previous_control, kDt);
        }
    }
    bool mppi_started = false;

    const std::size_t steps = straight ? static_cast<std::size_t>(5.0 / kDt) : kSteps;
    for (std::size_t step = 0; step <= steps; ++step) {
        const double time = step * kDt;
        const auto diagnostics = plant.evaluate(state, {});
        const double eta_dot = state.yaw_rate_tractor - state.yaw_rate_trailer;

        trajectory << std::fixed << std::setprecision(8)
            << time << ',' << algorithm_name(algorithm) << ','
            << (straight ? "straight" : phase_name(time, controller_start, powered))
            << ',' << state.x << ',' << state.y << ',' << state.psi_tractor
            << ',' << state.psi_trailer << ',' << state.vx << ',' << state.vy
            << ',' << state.yaw_rate_tractor << ',' << state.yaw_rate_trailer
            << ',' << diagnostics.articulation_angle << ',' << eta_dot
            << ',' << state.steering_angle << ',' << diagnostics.trailer_slip_angle
            << ',' << diagnostics.aerodynamic_drag_force
            << ',' << diagnostics.rolling_resistance_force;

        if (step == steps) {
            trajectory << ",0.00000000,0.00000000,nan,nan,nan,nan,nan";
            // No command is applied at the terminal state; no tire-force sample.
            for (int column = 0; column < 30; ++column) trajectory << ",nan";
            trajectory << '\n';
            break;
        }

        truck_model::Control control{};
        const truck_model::MppiDiagnostics* mppi_diagnostics = nullptr;
        if (time < controller_start) {
            control = powered ? powered_turn::command(state, time, kDt, parameters)
                              : scripted_control(state, time);
        } else if (mppi != nullptr) {
            if (!mppi_started) {
                mppi->set_previous_control(previous_control);
                mppi_started = true;
            }
            control = mppi->compute(state);
            mppi_diagnostics = &mppi->last_diagnostics();
        } else {
            if (algorithm == Algorithm::stabilizer) {
                control = stabilizing_control(state);
            }
            const double last = previous_control.longitudinal_acceleration;
            const double step_limit = kMaxAccelerationJerk * kDt;
            control.longitudinal_acceleration = std::clamp(0.0, last - step_limit,
                                                          last + step_limit);
        }

        trajectory << ',' << control.steering_rate << ','
                   << control.longitudinal_acceleration;
        if (mppi_diagnostics != nullptr) {
            trajectory << ',' << mppi_diagnostics->effective_sample_size
                       << ',' << mppi_diagnostics->minimum_cost
                       << ',' << mppi_diagnostics->mean_cost
                       << ',' << mppi_diagnostics->maximum_weight
                       << ',' << mppi_diagnostics->mean_minimum_cost_gap;
        } else {
            trajectory << ",nan,nan,nan,nan,nan";
        }
        // Use the command actually applied, not evaluate(state, {}): throttle
        // and braking affect the available lateral force through the friction circle.
        const auto tire = plant.evaluate(state, control);
        const auto write_axle = [&](const truck_model::AxleForce& actual,
                                    const truck_model::AxleForce& requested,
                                    double normal_load, double slip) {
            const double limit = parameters.friction_coefficient * normal_load;
            const double rho = std::hypot(actual.longitudinal, actual.lateral) / limit;
            const double rho_requested =
                std::hypot(requested.longitudinal, requested.lateral) / limit;
            trajectory << ',' << actual.longitudinal << ',' << actual.lateral
                       << ',' << requested.longitudinal << ',' << requested.lateral
                       << ',' << normal_load << ',' << limit << ',' << rho
                       << ',' << rho_requested << ',' << (rho_requested > 1.0)
                       << ',' << slip;
        };
        write_axle(tire.front_force, tire.front_force_requested,
                   tire.front_normal_load, tire.front_slip_angle);
        write_axle(tire.rear_force, tire.rear_force_requested,
                   tire.rear_normal_load, tire.rear_slip_angle);
        write_axle(tire.trailer_force, tire.trailer_force_requested,
                   tire.trailer_normal_load, tire.trailer_slip_angle);
        trajectory << '\n';
        previous_control = control;
        state = plant.step(state, control, kDt, truck_model::Integrator::rk4);
        if (!finite_state(state)) {
            throw std::runtime_error(
                std::string("non-finite state for ") + algorithm_name(algorithm));
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::filesystem::path output_directory =
        argc > 1 ? argv[1] : "experements/csv/diagnostic";
    bool quick = false;
    bool straight = false;
    bool peak = false;
    bool powered = false;
    bool sample_straightening = false;
    for (int i = 2; i < argc; ++i) {
        const std::string option = argv[i];
        if (option == "--quick") quick = true;
        else if (option == "--straight") straight = true;
        else if (option == "--peak") peak = true;
        else if (option == "--powered-turn") powered = true;
        else if (option == "--sample-straightening") sample_straightening = true;
        else {
            std::cerr << "unknown option: " << option << '\n';
            return 1;
        }
    }
    const std::size_t samples = quick ? 128 : 1000;
    if ((straight && peak) || (powered && (straight || peak))) {
        std::cerr << "select one of --straight, --peak or --powered-turn\n";
        return 1;
    }
    double controller_start = kControllerStart;
    if (straight) controller_start = 0.0;
    if (peak) controller_start = kStraightenStart;
    if (powered) controller_start = powered_turn::handoff;
    const std::size_t straightening_samples = sample_straightening ? samples / 125 : 0;
    std::filesystem::create_directories(output_directory);

    const auto output_file = output_directory /
        (powered ? "mppi_powered_turn_trajectories.csv" :
         straight ? "mppi_straight_trajectories.csv" : "mppi_impulse_trajectories.csv");
    std::ofstream trajectories(output_file);
    if (!trajectories) {
        std::cerr << "cannot open MPPI impulse experiment output files\n";
        return 1;
    }

    trajectories << "t,algorithm,phase,x,y,psi1,psi2,vx,vy,r1,r2,eta,"
                    "eta_dot,delta,trailer_slip,aerodynamic_drag,"
                    "rolling_resistance,steering_rate,ax,mppi_ess,"
                    "mppi_min_cost,mppi_mean_cost,mppi_max_weight,"
                    "mppi_mean_min_cost_gap";
    for (const char* axle : {"front", "rear", "trailer"}) {
        for (const char* field : {"fx", "fy", "fx_requested", "fy_requested", "fz",
                                  "friction_limit", "rho", "rho_requested", "saturated", "slip_angle"}) {
            trajectories << ',' << axle << '_' << field;
        }
    }
    trajectories << '\n';

    constexpr std::array<Algorithm, 4> algorithms{
        Algorithm::uncontrolled, Algorithm::stabilizer,
        Algorithm::mppi_steering, Algorithm::mppi_full};
    try {
        for (Algorithm algorithm : algorithms) {
            run_episode(algorithm, samples, straightening_samples, controller_start, powered,
                        trajectories);
            std::cout << "completed " << algorithm_name(algorithm) << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << "MPPI impulse experiment failed: " << error.what() << '\n';
        return 1;
    }

    std::cout << "controller starts at t=" << controller_start << " s, "
              << straightening_samples << '/' << samples << " straightening samples\n";
    std::cout << "wrote " << output_file << '\n';
}
