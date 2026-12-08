#include "truck_model/truck_model.hpp"
#include "controller/mppi_controller.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void require_near(double actual, double expected, double tolerance, const char* message) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
        std::cerr << message << ": actual=" << actual << " expected=" << expected << '\n';
        throw std::runtime_error(message);
    }
}

void test_straight_coast() {
    truck_model::Parameters p;
    p.drag_coefficient = 0.0;
    p.rolling_resistance_coefficient = 0.0;
    truck_model::TruckModel model(p);
    truck_model::State state{};
    state.vx = 12.0;
    const auto next = model.step(state, {}, 0.1);
    require_near(next.x, 1.2, 1e-10, "straight-line x");
    require_near(next.y, 0.0, 1e-10, "straight-line y");
    require_near(next.vx, 12.0, 1e-10, "coasting vx");
    require_near(next.vy, 0.0, 1e-10, "coasting vy");
}

void test_steering_and_control_limits() {
    truck_model::TruckModel model;
    truck_model::State state{};
    state.vx = 10.0;
    truck_model::Control control{100.0, 100.0};
    const auto derivative = model.derivative(state, control);
    require_near(derivative.steering_angle, model.parameters().max_steering_rate, 1e-12,
                 "steering-rate clamp");
    // Allow enough time to reach the angle stop at 18 deg/s.
    for (int i = 0; i < 40; ++i) state = model.step(state, control, 0.05);
    require_near(state.steering_angle, model.parameters().max_steering_angle, 1e-12,
                 "steering-angle clamp");
}

void test_friction_circles() {
    truck_model::TruckModel model;
    truck_model::State state{};
    state.vx = 20.0;
    state.vy = 15.0;
    state.steering_angle = 0.5;
    const auto d = model.evaluate(state, {0.0, -8.0});
    const auto& p = model.parameters();
    require(std::hypot(d.front_force.longitudinal, d.front_force.lateral) <=
                p.friction_coefficient * d.front_normal_load + 1e-8,
            "front friction circle");
    require(std::hypot(d.rear_force.longitudinal, d.rear_force.lateral) <=
                p.friction_coefficient * d.rear_normal_load + 1e-8,
            "rear friction circle");
    require(std::hypot(d.trailer_force.longitudinal, d.trailer_force.lateral) <=
                p.friction_coefficient * d.trailer_normal_load + 1e-8,
            "trailer friction circle");
    require_near(d.front_force_requested.lateral,
                 -p.front_cornering_stiffness * d.front_slip_angle, 1e-8,
                 "diagnostics preserve front tire force before saturation");
    const auto check_force = [&](truck_model::AxleForce actual,
                                  truck_model::AxleForce requested, double fz) {
        const double demand = std::hypot(requested.longitudinal, requested.lateral);
        const double limit = p.friction_coefficient * fz;
        require(demand > limit, "test excites tire saturation");
        require_near(actual.longitudinal, requested.longitudinal * limit / demand,
                     1e-8, "reported longitudinal force matches circle projection");
        require_near(actual.lateral, requested.lateral * limit / demand,
                     1e-8, "reported lateral force matches circle projection");
    };
    check_force(d.front_force, d.front_force_requested, d.front_normal_load);
    check_force(d.rear_force, d.rear_force_requested, d.rear_normal_load);
    check_force(d.trailer_force, d.trailer_force_requested, d.trailer_normal_load);
    const auto quiet = model.evaluate({}, {0, 0.1});
    require_near(quiet.rear_force_requested.longitudinal,
                 (p.tractor_mass + p.trailer_mass) * 0.1, 1e-8,
                 "requested force includes throttle command");
    require_near(quiet.rear_force.longitudinal, quiet.rear_force_requested.longitudinal,
                 1e-8, "unsaturated force is unchanged");
}

void test_mppi_returns_limited_finite_control() {
    truck_model::MppiConfig config;
    config.horizon = 8;
    config.samples = 32;
    config.dt = 0.02;
    config.random_seed = 123;
    truck_model::MppiController controller(truck_model::TruckModel{}, config);

    truck_model::State state{};
    state.vx = 15.0;
    state.vy = 1.0;
    state.psi_trailer = -0.08;
    const auto control = controller.compute(state);
    const auto& p = truck_model::Parameters{};
    require(std::isfinite(control.steering_rate) &&
                std::isfinite(control.longitudinal_acceleration),
            "MPPI control must be finite");
    require(std::abs(control.steering_rate) <= p.max_steering_rate + 1e-12,
            "MPPI steering rate must be limited");
    require(control.longitudinal_acceleration >= -p.max_braking_deceleration - 1e-12 &&
                control.longitudinal_acceleration <= p.max_acceleration + 1e-12,
            "MPPI acceleration must be limited");
    require(controller.nominal_controls().size() == config.horizon,
            "MPPI warm-start plan must keep its horizon");
}

void test_rollout_matches_repeated_step() {
    truck_model::TruckModel model;
    truck_model::State initial{};
    initial.vx = 8.0;
    std::vector<truck_model::Control> controls(20, {0.03, 0.1});
    std::vector<truck_model::State> states(controls.size() + 1);
    model.rollout(initial, controls.data(), controls.size(), 0.02, states.data());
    auto manual = initial;
    for (const auto& control : controls) manual = model.step(manual, control, 0.02);
    const auto a = manual.as_array();
    const auto b = states.back().as_array();
    for (std::size_t i = 0; i < a.size(); ++i) {
        require_near(a[i], b[i], 1e-12, "rollout equivalence");
    }
}

void test_invalid_dt() {
    truck_model::TruckModel model;
    bool threw = false;
    try { static_cast<void>(model.step({}, {}, 0.0)); }
    catch (const std::invalid_argument&) { threw = true; }
    require(threw, "zero dt must fail");
}

void test_nominal_rollout_stays_finite() {
    truck_model::TruckModel model;
    truck_model::State state{};
    state.vx = 15.0;
    for (int i = 0; i < 500; ++i) {
        const double steering_rate = i < 100 ? 0.15 : (i < 200 ? -0.15 : 0.0);
        state = model.step(state, {steering_rate, 0.0}, 0.01);
        for (const double value : state.as_array()) {
            require(std::isfinite(value), "nominal rollout must stay finite");
        }
    }
}


template <typename Function>
void require_invalid_argument(Function function, const char* message) {
    bool threw = false;
    try { function(); }
    catch (const std::invalid_argument&) { threw = true; }
    require(threw, message);
}

void test_resistance_and_static_loads() {
    truck_model::TruckModel model;
    const auto& p = model.parameters();
    const double mass = p.tractor_mass + p.trailer_mass;
    for (double speed : {-12.0, 0.0, 12.0}) {
        truck_model::State state{};
        state.vx = speed;
        const auto d = model.evaluate(state, {});
        const double drag = -0.5 * p.air_density * p.drag_coefficient *
            p.frontal_area * speed * std::abs(speed);
        const double rolling = -p.rolling_resistance_coefficient * mass * p.gravity *
            std::tanh(speed / p.rolling_resistance_smoothing_speed);
        require_near(d.aerodynamic_drag_force, drag, 1e-10, "drag law");
        require_near(d.rolling_resistance_force, rolling, 1e-10, "rolling law");
        require_near(d.front_normal_load + d.rear_normal_load + d.trailer_normal_load,
                     mass * p.gravity, 1e-8, "vertical force balance");
        require_near(d.trailer_normal_load * (p.b1 + p.b3),
                     p.trailer_mass * p.gravity * p.b1, 1e-8, "trailer moment balance");
        require_near(d.front_normal_load * p.l1 - d.rear_normal_load * p.l3 +
                     (p.trailer_mass * p.gravity - d.trailer_normal_load) * p.l2,
                     0.0, 1e-8, "tractor moment balance");
        // Reverse slip physics is outside the model's scope.
        if (speed >= 0.0) {
            require_near(model.derivative(state, {}).vx, (drag + rolling) / mass,
                         1e-12, "straight resistance acceleration");
        }
    }
    truck_model::State state{};
    state.vx = 12.0;
    const auto next = model.step(state, {}, 0.1);
    require(next.vx < state.vx && next.x < 1.2 && next.x > 0.0,
            "coasting with resistance must slow down");
}

void test_force_distribution_and_slip() {
    truck_model::TruckModel model;
    const auto& p = model.parameters();
    truck_model::State state{};
    state.vx = 10.0;
    const double mass = p.tractor_mass + p.trailer_mass;
    const auto drive = model.evaluate(state, {0.0, 0.1});
    require_near(drive.front_force.longitudinal, 0.0, 1e-12, "front is not driven");
    require_near(drive.rear_force.longitudinal, mass * 0.1, 1e-10, "rear drive");
    require_near(drive.trailer_force.longitudinal, 0.0, 1e-12, "trailer is not driven");
    const auto brake = model.evaluate(state, {0.0, -0.1});
    require_near(brake.front_force.longitudinal / brake.front_normal_load,
                 -0.1 / p.gravity, 1e-12, "front brake distribution");
    require_near(brake.rear_force.longitudinal / brake.rear_normal_load,
                 -0.1 / p.gravity, 1e-12, "rear brake distribution");
    require_near(brake.trailer_force.longitudinal / brake.trailer_normal_load,
                 -0.1 / p.gravity, 1e-12, "trailer brake distribution");
    state.vy = 0.01;
    const auto slip = model.evaluate(state, {});
    const double alpha = std::atan2(state.vy, state.vx);
    require_near(slip.front_slip_angle, alpha, 1e-12, "front slip");
    require_near(slip.rear_slip_angle, alpha, 1e-12, "rear slip");
    require_near(slip.trailer_slip_angle, alpha, 1e-12, "trailer slip");
    require_near(slip.front_force.lateral, -p.front_cornering_stiffness * alpha,
                 1e-10, "front cornering stiffness is per axle");
    require_near(slip.rear_force.lateral, -p.rear_cornering_stiffness * alpha,
                 1e-10, "rear cornering stiffness is per axle");
    require_near(slip.trailer_force.lateral, -p.trailer_cornering_stiffness * alpha,
                 1e-10, "trailer cornering stiffness is per axle");
    state.vx = 0.0;
    require_near(model.evaluate(state, {}).front_slip_angle,
                 std::atan2(state.vy, p.minimum_slip_speed), 1e-12,
                 "slip regularization at zero speed");
}

void test_state_kinematics_and_integrators() {
    const std::array<double, 9> values{1, 2, 0.4, 0.2, 8, 0.1, 0.02, 0.01, 0.03};
    const auto state = truck_model::State::from_array(values);
    require(state.as_array() == values, "state array round trip");
    truck_model::TruckModel model;
    const truck_model::Control control{0.01, 0.1};
    const auto derivative = model.derivative(state, control);
    require_near(derivative.x, state.vx * std::cos(state.psi_tractor) -
                 state.vy * std::sin(state.psi_tractor), 1e-12, "world x velocity");
    require_near(derivative.y, state.vx * std::sin(state.psi_tractor) +
                 state.vy * std::cos(state.psi_tractor), 1e-12, "world y velocity");
    require_near(derivative.psi_tractor, state.yaw_rate_tractor, 1e-12, "tractor yaw");
    require_near(derivative.psi_trailer, state.yaw_rate_trailer, 1e-12, "trailer yaw");
    const auto euler = model.step(state, control, 0.001, truck_model::Integrator::euler);
    const auto d = derivative.as_array();
    const auto e = euler.as_array();
    for (std::size_t i = 0; i < values.size(); ++i)
        require_near(e[i], values[i] + 0.001 * d[i], 1e-12, "Euler update");
    // RK4 refinement against a much finer solution in the unsaturated regime.
    auto integrate = [&](double dt, int steps) {
        auto result = state;
        for (int i = 0; i < steps; ++i) result = model.step(result, control, dt);
        return result.as_array();
    };
    const auto coarse = integrate(0.01, 10);
    const auto fine = integrate(0.005, 20);
    const auto reference = integrate(0.0005, 200);
    double coarse_error = 0.0, fine_error = 0.0;
    for (std::size_t i = 0; i < values.size(); ++i) {
        coarse_error += std::abs(coarse[i] - reference[i]);
        fine_error += std::abs(fine[i] - reference[i]);
    }
    require(fine_error < coarse_error / 8.0, "RK4 refinement must reduce error");
}

void test_invalid_inputs_and_steering_boundary() {
    truck_model::TruckModel model;
    for (double dt : {0.0, -0.1, std::numeric_limits<double>::infinity(),
                      std::numeric_limits<double>::quiet_NaN()}) {
        require_invalid_argument([&] { (void)model.step({}, {}, dt); }, "invalid dt");
    }
    require_invalid_argument([&] { model.rollout({}, nullptr, 0, 0.01, nullptr); },
                             "null output buffer");
    truck_model::State output;
    require_invalid_argument([&] { model.rollout({}, nullptr, 1, 0.01, &output); },
                             "null controls for nonempty rollout");
    truck_model::State state{};
    state.steering_angle = 10.0;
    model.rollout(state, nullptr, 0, 0.01, &output);
    require_near(output.steering_angle, model.parameters().max_steering_angle,
                 1e-12, "empty rollout projects initial steering");
    for (double sign : {-1.0, 1.0}) {
        state.steering_angle = sign * model.parameters().max_steering_angle;
        require_near(model.derivative(state, {sign, 0}).steering_angle, 0.0,
                     1e-12, "outward steering blocked");
        require_near(model.derivative(state, {-sign, 0}).steering_angle,
                     -sign * std::min(1.0, model.parameters().max_steering_rate),
                     1e-12, "inward steering allowed");
        const auto saturated = model.evaluate(state, {0, sign * 100});
        const auto bounded = model.evaluate(state, {0, sign * 4});
        for (std::size_t i = 0; i < 4; ++i)
            require_near(saturated.generalized_force[i], bounded.generalized_force[i],
                         1e-12, "acceleration clamp before force calculation");
    }
    truck_model::Parameters p;
    p.tractor_mass = -1;
    require_invalid_argument([&] { truck_model::TruckModel invalid(p); }, "negative mass");
}

void test_mppi_cost_reference_history_and_diagnostics() {
    truck_model::TruckModel model;
    truck_model::MppiConfig config;
    config.horizon = 1;
    config.samples = 4;
    config.steering_rate_noise_std = 0;
    config.acceleration_noise_std = 0;
    truck_model::MppiCostWeights weights;
    truck_model::MppiReference reference{0.04, 0.03, -0.02};
    truck_model::MppiController controller(model, config, weights);
    controller.set_reference(reference);
    require_near(controller.reference().articulation_angle, reference.articulation_angle,
                 1e-12, "reference setter and getter");
    controller.reset({0.1, 0.2});
    controller.set_previous_control({-0.1, -0.3});
    truck_model::State state{};
    state.vx = 8;
    const auto predicted = model.step(state, {0.1, 0.2}, config.dt);
    const auto sq = [](double v) { return v * v; };
    const double expected = sq((predicted.yaw_rate_tractor - reference.tractor_yaw_rate) / 0.3)
        + sq((predicted.psi_tractor - predicted.psi_trailer - reference.articulation_angle) / 0.1)
        + sq((predicted.yaw_rate_tractor - predicted.yaw_rate_trailer - reference.articulation_rate) / 0.4)
        + 0.1 * (sq(0.1 / model.parameters().max_steering_rate) + sq(0.2 / 4.0))
        + 0.1 * (sq(0.2 / 0.5) + sq(0.5 / 0.5));
    const auto command = controller.compute(state);
    require_near(command.steering_rate, 0.1, 1e-12, "zero-noise plan preserved");
    require_near(command.longitudinal_acceleration, 0.2, 1e-12, "zero-noise acceleration");
    require_near(controller.last_best_cost(), expected, 1e-10, "normalized stage and change cost");
    const auto& diagnostics = controller.last_diagnostics();
    require_near(diagnostics.minimum_cost, expected, 1e-10, "minimum cost");
    require_near(diagnostics.mean_cost, expected, 1e-10, "mean cost");
    require_near(diagnostics.effective_sample_size, 4.0, 1e-12, "uniform sample ESS");
    require_near(diagnostics.maximum_weight, 0.25, 1e-12, "uniform maximum weight");
    require_near(diagnostics.mean_minimum_cost_gap, 0.0, 1e-12, "uniform cost gap");
    require_near(controller.nominal_controls().back().steering_rate, 0.0, 1e-12,
                 "warm-start zero tail");
    controller.reset({100, -100});
    require_near(controller.nominal_controls().front().steering_rate,
                 model.parameters().max_steering_rate, 1e-12, "reset clamps steering");
    require_near(controller.nominal_controls().front().longitudinal_acceleration,
                 -model.parameters().max_braking_deceleration, 1e-12, "reset clamps braking");
    require_near(controller.last_best_cost(), 0.0, 1e-12, "reset clears best cost");
}

void test_mppi_reproducibility_and_invalid_configuration() {
    truck_model::MppiConfig config;
    config.horizon = 3;
    config.samples = 12;
    truck_model::MppiController a(truck_model::TruckModel{}, config);
    truck_model::MppiController b(truck_model::TruckModel{}, config);
    truck_model::State state{};
    state.vx = 8;
    state.psi_trailer = -0.05;
    for (int i = 0; i < 2; ++i) {
        const auto ua = a.compute(state), ub = b.compute(state);
        require_near(ua.steering_rate, ub.steering_rate, 1e-12, "seed reproducibility steering");
        require_near(ua.longitudinal_acceleration, ub.longitudinal_acceleration, 1e-12,
                     "seed reproducibility acceleration");
    }
    config.horizon = 0;
    require_invalid_argument([&] { truck_model::MppiController invalid(truck_model::TruckModel{}, config); },
                             "zero MPPI horizon");
    config.horizon = 3;
    config.samples = 0;
    require_invalid_argument([&] { truck_model::MppiController invalid(truck_model::TruckModel{}, config); },
                             "zero MPPI samples");
    config.samples = 12;
    config.temperature = 0;
    require_invalid_argument([&] { truck_model::MppiController invalid(truck_model::TruckModel{}, config); },
                             "zero MPPI temperature");
    config.temperature = 10;
    truck_model::MppiCostWeights weights;
    weights.acceleration_change = -1;
    require_invalid_argument([&] { truck_model::MppiController invalid(truck_model::TruckModel{}, config, weights); },
                             "negative cost weight");
    truck_model::MppiCostScales scales;
    scales.articulation_rate = 0;
    require_invalid_argument([&] { truck_model::MppiController invalid(truck_model::TruckModel{}, config, {}, {}, scales); },
                             "zero state scale");
    state.vx = std::numeric_limits<double>::quiet_NaN();
    bool threw = false;
    try { (void)a.compute(state); }
    catch (const std::runtime_error&) { threw = true; }
    require(threw, "all-invalid samples must fail");
}

void test_mppi_preserves_straight_motion() {
    truck_model::Parameters parameters;
    parameters.friction_coefficient = 0.2;
    truck_model::TruckModel model(parameters);
    for (unsigned seed : {1u, 41u, 42u}) {
        truck_model::MppiConfig config;
        config.horizon = 50;
        config.samples = 128;
        config.temperature = 100;
        config.steering_rate_noise_std = 0.8;
        config.acceleration_noise_std = 1.2;
        config.random_seed = seed;
        truck_model::MppiController controller(model, config);
        truck_model::State state{};
        state.vx = 3;
        for (int step = 0; step < 25; ++step) {
            const auto command = controller.compute(state);
            const auto& d = controller.last_diagnostics();
            require(!d.update_accepted, "reject noisy update at zero-cost equilibrium");
            require(d.candidate_cost > d.nominal_cost, "straight candidate is worse");
            require_near(d.selected_cost, 0, 1e-12, "straight selected cost");
            require_near(command.steering_rate, 0, 1e-12, "no spontaneous steering");
            require_near(command.longitudinal_acceleration, 0, 1e-12, "no spontaneous throttle");
            state = model.step(state, command, config.dt);
            require_near(state.vy, 0, 1e-12, "straight lateral velocity");
            require_near(state.steering_angle, 0, 1e-12, "straight wheel angle");
        }
    }
}

void test_mppi_accepts_improvement() {
    truck_model::Parameters parameters;
    parameters.friction_coefficient = 0.2;
    truck_model::TruckModel model(parameters);
    truck_model::MppiConfig config;
    config.horizon = 150;
    config.samples = 1000;
    config.temperature = 100;
    config.steering_rate_noise_std = 0.8;
    config.acceleration_noise_std = 1.2;
    config.random_seed = 42;
    truck_model::MppiCostWeights weights;
    weights.control_effort = 0.25;
    weights.steering_rate_change = 0.5;
    weights.acceleration_change = 0.5;
    truck_model::MppiController controller(model, config, weights);
    truck_model::State state{};
    state.vx = 3;
    state.vy = 0.5;
    state.yaw_rate_tractor = 0.1;
    state.psi_trailer = -0.1;
    const auto command = controller.compute(state);
    const auto& d = controller.last_diagnostics();
    require(d.update_accepted && d.candidate_cost < d.nominal_cost,
            "accept useful update in disturbed state");
    require_near(d.selected_cost, d.candidate_cost, 1e-12, "selected improved cost");
    require(std::abs(command.steering_rate) + std::abs(command.longitudinal_acceleration) > 1e-6,
            "guard must not disable recovery control");
}

void test_mppi_rejection_shifts_once_and_keeps_history() {
    truck_model::TruckModel model;
    truck_model::MppiConfig config;
    config.horizon = 2;
    config.samples = 4;
    config.steering_rate_noise_std = 0;
    config.acceleration_noise_std = 0;
    truck_model::MppiCostWeights weights;
    weights.tractor_yaw_rate = weights.articulation_angle = weights.articulation_rate = 0;
    weights.control_effort = weights.steering_rate_change = 0;
    weights.acceleration_change = 1;
    truck_model::MppiController controller(model, config, weights);
    controller.reset({0, 0.2});
    controller.set_previous_control({0, -0.3});
    truck_model::State state{};
    state.vx = 8;
    // [0.2, 0.2] -> [0.2, 0] -> [0, 0]. Each equal-cost update is rejected.
    const double expected_commands[]{0.2, 0.2, 0};
    const double expected_costs[]{1.0, 0.16, 0.16};
    for (int i = 0; i < 3; ++i) {
        const auto command = controller.compute(state);
        const auto& d = controller.last_diagnostics();
        require(!d.update_accepted, "ties retain nominal plan");
        require_near(command.longitudinal_acceleration, expected_commands[i], 1e-12,
                     "rejected plan shifted exactly once");
        require_near(d.nominal_cost, expected_costs[i], 1e-12, "nominal uses actual command history");
        require_near(d.candidate_cost, expected_costs[i], 1e-12, "candidate uses same history");
        state = model.step(state, command, config.dt);
    }
}

void test_mppi_acceleration_jerk_limit() {
    truck_model::TruckModel model;
    truck_model::MppiConfig config;
    config.horizon = 6;
    config.samples = 32;
    config.max_acceleration_jerk = 2.0;
    config.acceleration_noise_std = 1.2;
    config.noise_knot_steps = 5;
    truck_model::State state{};
    state.vx = 3;
    state.psi_tractor = 0.05;
    // Exercise both signs, saturation, handoff, and horizon=1 tail handling.
    for (std::size_t horizon : {std::size_t{1}, std::size_t{6}}) {
        config.horizon = horizon;
        for (double initial : {-4.0, 4.0}) {
            truck_model::MppiController controller(model, config);
            controller.set_previous_control({0, initial});
            double previous = initial;
            for (int tick = 0; tick < 25; ++tick) {
                const auto command = controller.compute(state);
                require(std::abs(command.longitudinal_acceleration - previous) <=
                            2.0 * config.dt + 1e-12, "issued command respects jerk at handoff and later ticks");
                previous = command.longitudinal_acceleration;
                double plan_previous = previous;
                for (const auto& control : controller.nominal_controls()) {
                    require(std::abs(control.longitudinal_acceleration - plan_previous) <=
                                2.0 * config.dt + 1e-12, "shifted plan including tail respects jerk");
                    require(std::abs(control.longitudinal_acceleration) <= 4.0,
                            "jerk projection preserves acceleration limits");
                    plan_previous = control.longitudinal_acceleration;
                }
            }
        }
    }
    // Zero-noise proposals must simulate the feasible ramp, not the raw zero plan.
    config.horizon = 1;
    config.steering_rate_noise_std = config.acceleration_noise_std = 0;
    truck_model::MppiCostWeights weights;
    weights.tractor_yaw_rate = weights.articulation_angle = weights.articulation_rate = 0;
    weights.steering_rate_change = weights.acceleration_change = 0;
    weights.control_effort = 1;
    truck_model::MppiController controller(model, config, weights);
    controller.set_previous_control({0, 1.0});
    const auto command = controller.compute(state);
    require_near(command.longitudinal_acceleration, 0.96, 1e-12, "handoff ramps down by jerk times dt");
    require_near(controller.last_diagnostics().minimum_cost, std::pow(0.96 / 4.0, 2),
                 1e-12, "sample cost evaluates jerk-limited commands");
    require(!controller.last_diagnostics().update_accepted, "equal feasible plan is retained");
    for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        config.max_acceleration_jerk = invalid;
        require_invalid_argument([&] { truck_model::MppiController bad(model, config); },
                                 "invalid jerk limit");
    }
}

void test_mppi_straightening_samples() {
    truck_model::TruckModel model;
    truck_model::MppiConfig config;
    config.horizon = 4;
    config.samples = 4;
    config.straightening_samples = 1;
    config.steering_rate_noise_std = config.acceleration_noise_std = 1e-14;
    truck_model::MppiCostWeights weights;
    weights.tractor_yaw_rate = weights.articulation_angle = weights.articulation_rate = 0;
    weights.steering_rate_change = weights.acceleration_change = 0;
    weights.control_effort = 1;
    const double limit = model.parameters().max_steering_rate;
    for (double sign : {-1.0, 1.0}) {
        truck_model::State state{};
        state.vx = 5;
        state.steering_angle = sign * 1.5 * limit * config.dt;
        truck_model::MppiController controller(model, config, weights);
        controller.reset({sign * limit, 1.0});
        const auto command = controller.compute(state);
        // The extra plan uses rates opposite the angle: full, half, zero, zero.
        const double acceleration_cost = config.horizon / 16.0;
        const double straightening_cost = 1.25 + acceleration_cost;
        const double nominal_cost = 4.0 + acceleration_cost;
        require_near(controller.last_best_cost(), straightening_cost, 1e-10,
                     "straightening rates stop at the neutral angle");
        require_near(controller.last_diagnostics().mean_cost,
                     (3 * nominal_cost + straightening_cost) / 4, 1e-10,
                     "only the requested samples switch center");
        const double neutral_weight = 1.0 / (1.0 + 3.0 *
            std::exp(-(nominal_cost - straightening_cost) / config.temperature));
        require_near(command.steering_rate, sign * limit * (1 - 2 * neutral_weight),
                     1e-10, "weighted update includes displacement of the sample center");
    }
    config.straightening_samples = config.samples + 1;
    require_invalid_argument([&] { truck_model::MppiController bad(model, config); },
                             "straightening samples must fit within sample budget");
}

void test_mppi_noise_knots() {
    truck_model::TruckModel model;
    truck_model::MppiCostWeights weights;
    weights.tractor_yaw_rate = weights.articulation_angle = weights.articulation_rate = 0;
    weights.control_effort = 1;
    weights.steering_rate_change = weights.acceleration_change = 0;
    truck_model::State state{};
    state.vx = 3;
    for (std::size_t horizon : {1u, 4u, 8u, 11u}) {
        for (std::size_t stride : {1u, 5u}) {
            truck_model::MppiConfig config;
            config.horizon = horizon;
            config.samples = 1;
            config.noise_knot_steps = stride;
            config.acceleration_noise_std = 1.2;
            config.max_acceleration_jerk = 2;
            // Independently construct explicit knots and the expected sampled cost.
            std::mt19937_64 rng(config.random_seed);
            std::normal_distribution<double> steer(0, config.steering_rate_noise_std);
            std::normal_distribution<double> accel(0, config.acceleration_noise_std);
            std::vector<std::size_t> indices{0};
            while (indices.back() < horizon - 1)
                indices.push_back(std::min(indices.back() + stride, horizon - 1));
            std::vector<truck_model::Control> knots;
            for (auto index : indices) {
                (void)index;
                knots.push_back({steer(rng), accel(rng)});
            }
            double expected_cost = 0;
            double previous_acceleration = 0;
            for (std::size_t k = 0; k < horizon; ++k) {
                const auto upper = std::lower_bound(indices.begin(), indices.end(), k);
                const std::size_t right = upper - indices.begin();
                const std::size_t left = right == 0 ? 0 : right - 1;
                const double t = left == right ? 0 :
                    double(k - indices[left]) / double(indices[right] - indices[left]);
                const double omega = std::clamp(
                    knots[left].steering_rate * (1 - t) + knots[right].steering_rate * t,
                    -model.parameters().max_steering_rate, model.parameters().max_steering_rate);
                const double raw_a = std::clamp(
                    knots[left].longitudinal_acceleration * (1 - t) +
                    knots[right].longitudinal_acceleration * t, -4.0, 4.0);
                const double a = std::clamp(raw_a, previous_acceleration - 0.04,
                                           previous_acceleration + 0.04);
                expected_cost += std::pow(omega / model.parameters().max_steering_rate, 2)
                    + std::pow(a / 4.0, 2);
                previous_acceleration = a;
            }
            truck_model::MppiController controller(model, config, weights);
            (void)controller.compute(state);
            require_near(controller.last_best_cost(), expected_cost, 1e-12,
                         "cost uses interpolated knots followed by jerk projection");
        }
    }
    truck_model::MppiConfig invalid;
    invalid.noise_knot_steps = 0;
    require_invalid_argument([&] { truck_model::MppiController bad(model, invalid); },
                             "zero noise knot spacing");
}

} // namespace

int main() {
    try {
        test_mppi_straightening_samples();
        test_mppi_noise_knots();
        test_mppi_acceleration_jerk_limit();
        test_mppi_preserves_straight_motion();
        test_mppi_accepts_improvement();
        test_mppi_rejection_shifts_once_and_keeps_history();
        test_resistance_and_static_loads();
        test_force_distribution_and_slip();
        test_state_kinematics_and_integrators();
        test_invalid_inputs_and_steering_boundary();
        test_mppi_cost_reference_history_and_diagnostics();
        test_mppi_reproducibility_and_invalid_configuration();
        test_straight_coast();
        test_steering_and_control_limits();
        test_friction_circles();
        test_mppi_returns_limited_finite_control();
        test_rollout_matches_repeated_step();
        test_invalid_dt();
        test_nominal_rollout_stays_finite();
        std::cout << "All truck model tests passed\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& error) {
        std::cerr << "Test failure: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
