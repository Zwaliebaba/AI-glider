// Review D: patched copy of simulator/src/sensors.h. Additions are marked "review D".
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

    // review D: what the sensors last delivered, for the probes.
    const ImuSample &last_imu() const { return last_imu_; }
    double last_pressure() const { return last_pressure_; }
    double last_dynamic() const { return last_dynamic_; }
    Vec3 gyro_offset() const { return gyro_offset_; }
    Vec3 accel_offset() const { return accel_offset_; }

private:
    double noise(double size) { return size * normal_(random_); }
    Vec3 noise3(double size) { return vec3(noise(size), noise(size), noise(size)); }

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

    // review D: state of the injected terms. A second random generator keeps the original
    // sequence untouched.
    double extra(double size) { return size * extra_normal_(extra_random_); }
    std::mt19937 extra_random_;
    std::normal_distribution<double> extra_normal_;
    std::uniform_real_distribution<double> extra_uniform_{0.0, 1.0};
    Vec3 last_rates_{0, 0, 0};
    double vib_phase_ = 0;
    ImuSample last_imu_{};
    bool gnss_filter_started_ = false;
    Vec3 gnss_filtered_position_{0, 0, 0}, gnss_filtered_velocity_{0, 0, 0};
    GnssFix last_fix_{};
    double last_pressure_ = 0, last_dynamic_ = 0;
    Vec3f last_field_{};
};
