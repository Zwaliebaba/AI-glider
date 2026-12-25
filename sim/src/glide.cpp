// Flies the glider with fixed controls and writes the trajectory as CSV.
//
//   glide [seconds] [elevator deg] [rudder deg] [throttle 0..1] [initial bank deg]
#include <cstdlib>
#include <iostream>

#include "sim/aircraft.h"

int main(int argc, char** argv) {
    const auto argument = [&](int index, double fallback) {
        return argc > index ? std::atof(argv[index]) : fallback;
    };
    const double seconds = argument(1, 60);
    const sim::Controls controls{sim::deg(argument(2, 0)), sim::deg(argument(3, 0)),
                                 argument(4, 0)};

    sim::Aircraft glider;
    glider.state().position = {0, 0, -100};
    glider.state().velocity = {7, 0, 0};
    glider.state().attitude = sim::Quat::fromEuler(sim::deg(argument(5, 0)), 0, 0);

    constexpr double dt = 0.002;
    constexpr int stepsPerRow = 50;
    std::cout << "time_s,north_m,east_m,altitude_m,airspeed_mps,sink_mps,roll_deg,pitch_deg,"
                 "yaw_deg,energy_J\n";
    for (int i = 0; i * dt <= seconds; ++i) {
        const sim::State& s = glider.state();
        if (i % stepsPerRow == 0) {
            std::cout << i * dt << ',' << s.position.x << ',' << s.position.y << ','
                      << s.altitude() << ',' << sim::norm(s.velocity) << ',' << s.velocity.z << ','
                      << sim::toDeg(s.attitude.roll()) << ',' << sim::toDeg(s.attitude.pitch())
                      << ',' << sim::toDeg(s.attitude.yaw()) << ',' << s.energyUsed << '\n';
        }
        glider.step(controls, {}, dt);
    }
}
