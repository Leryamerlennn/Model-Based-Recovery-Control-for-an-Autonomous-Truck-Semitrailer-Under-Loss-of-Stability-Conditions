#include "truck_model/truck_model.hpp"
#include "controller/mppi_controller.hpp"
#include "powered_turn.hpp"

#include <iomanip>
#include <iostream>
#include <vector>

int main() {
    truck_model::Parameters parameters;
    parameters.friction_coefficient = 0.2;
    truck_model::TruckModel model(parameters);

    // Controller settings belong to the application, not to the vehicle model.
    truck_model::MppiConfig mppi_config;
    mppi_config.dt = 0.02;
    mppi_config.horizon = 100;  // 2 seconds = horizon * dt
    mppi_config.samples = 1000;
    mppi_config.temperature = 10.0;
    mppi_config.steering_rate_noise_std = 0.10;
    mppi_config.acceleration_noise_std = 0.50;
    mppi_config.random_seed = 42;  // repeatable simulation

    truck_model::MppiCostWeights cost_weights;
    cost_weights.tractor_yaw_rate = 10.0;
    cost_weights.articulation_angle = 200.0;
    cost_weights.articulation_rate = 20.0;
    cost_weights.control_effort = 0.01;

    truck_model::MppiController controller(model, mppi_config, cost_weights);

    constexpr std::size_t steps = 250;
    const double dt = mppi_config.dt;
    truck_model::State initial{};
    truck_model::Control previous{};
    for (std::size_t step = 0; step * dt < powered_turn::handoff; ++step) {
        previous = powered_turn::command(initial, step * dt, dt, parameters);
        initial = model.step(initial, previous, dt);
    }
    controller.set_previous_control(previous);
    std::vector<truck_model::Control> controls(steps);
    std::vector<truck_model::State> trajectory(steps + 1);
    trajectory[0] = initial;
    for (std::size_t i = 0; i < steps; ++i) {
        controls[i] = controller.compute(trajectory[i]);
        // controls[i] = truck_model::Control{0.0, 0.0};
        trajectory[i + 1] = model.step(trajectory[i], controls[i], dt);
    }

    std::cout
    << "t,x,y,psi_tractor,psi_trailer,vx,vy,r1,r2,delta,"
    << "steering_rate,longitudinal_acceleration\n";
    for (std::size_t i = 0; i < trajectory.size(); i += 10) {
        const auto values = trajectory[i].as_array();
        std::cout << std::fixed << std::setprecision(6) << i * dt;
        for (const double value : values) std::cout << ',' << value;
        if (i < controls.size()) {
            std::cout
                << ',' << controls[i].steering_rate
                << ',' << controls[i].longitudinal_acceleration;
        } else {
            std::cout << ",0,0";
        }
        std::cout << '\n';
    }
}

