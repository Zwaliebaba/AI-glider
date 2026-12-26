// Imitates the sensors of board 2, with noise, delays and faults. Values are typical for the
// kind of sensor; the real chips are chosen when board 2 is designed.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <random>

extern "C" {
#include "flight/autopilot.h"
#include "sim/aircraft.h"
}

enum class Fault { None, Gnss, Airspeed, Barometer, Compass, Inertial, Count };

class Sensors {
public:
    explicit Sensors(unsigned seed);

    // Call after every simulated millisecond, also before the launch and after the landing.
    void step(const AircraftState &state, Vec3 start, Vec3 wind, double throttle, std::uint32_t now_ms,
              Autopilot &autopilot);

    void set_fault(Fault fault) { fault_ = fault; }
    Fault fault() const { return fault_; }

private:
    double noise(double size) { return size * normal_(random_); }
    Vec3 noise3(double size) { const double x = noise(size); const double y = noise(size); const double z = noise(size); return vec3(x, y, z); }
    Vec3 noise3(double sx, double sy, double sz) { const double x = noise(sx); const double y = noise(sy); const double z = noise(sz); return vec3(x, y, z); }

    std::mt19937 random_;
    std::normal_distribution<double> normal_;
    Fault fault_ = Fault::None;

    // Errors that stay the same during a flight, different for each seed.
    Vec3 gyro_offset_, accel_offset_, compass_offset_;
    double airspeed_scale_, airspeed_offset_;

    Vec3 last_velocity_{0, 0, 0};
    Vec3 accel_sum_{0, 0, 0}, gyro_sum_{0, 0, 0};
    int samples_ = 0;
    Vec3 gnss_wander_{0, 0, 0};
    double pressure_wander_ = 0;
    struct Fix {
        std::uint32_t due_ms;
        GnssFix fix;
    };
    std::deque<Fix> fixes_;  // on their way: satellite positions arrive late
};
