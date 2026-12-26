// Review D: delays in the simulator, measured. Part 1: from a stick movement to the surface, with
// the pilot flying. Part 2: from a change at the inertial sensor to the surface, with the autopilot
// flying. Both by flying the same flight twice, once with the change and once without, and
// looking for the first millisecond in which they differ.
#include "harness.h"

namespace {

struct Trace {
    std::vector<double> command, surface;  // elevator, rad, every millisecond after the event
    std::vector<int> pulse;
};

// Glides with the pilot; at `offset_ms` after a fixed moment the pitch stick steps (or not).
Trace stick_step(Airframe airframe, int offset_ms, bool step) {
    g_inject = Inject{};
    Flight f(3);
    f.set_airframe(airframe);
    Channels c = sticks_after_climb(f);
    c[AUTOPILOT] = -1;
    c[THROTTLE] = -1;
    f.set_channels(c);
    f.advance(3.0 + offset_ms * 0.001);
    if (step) c[PITCH] = 0.4;
    f.set_channels(c);
    Trace t;
    for (int i = 0; i < 400; ++i) {
        f.advance(0.001);
        t.command.push_back(f.wanted().elevator);
        t.surface.push_back(f.controls().elevator);
        t.pulse.push_back(f.output().servo_us[1]);
    }
    return t;
}

// The autopilot flies level; at `offset_ms` after a fixed moment the gyro reads 0.3 rad/s more
// pitch rate (or not).
Trace gyro_step(Airframe airframe, int offset_ms, bool step) {
    g_inject = Inject{};
    g_inject.imu = true;
    g_inject.gyro_step[1] = step ? 0.3 : 0.0;
    Flight f(3);
    f.set_airframe(airframe);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(12.0 + offset_ms * 0.001);
    g_inject.start_ms = f.now_ms() + 1;  // the first millisecond that differs
    Trace t;
    for (int i = 0; i < 400; ++i) {
        f.advance(0.001);
        t.command.push_back(f.wanted().elevator);
        t.surface.push_back(f.controls().elevator);
        t.pulse.push_back(f.output().servo_us[1]);
    }
    g_inject = Inject{};
    return t;
}

void report(const char *what, Airframe airframe, Trace (*run)(Airframe, int, bool), int offsets) {
    Stat first_command, first_surface, tenth, half, most;
    for (int offset = 0; offset < offsets; ++offset) {
        const Trace with = run(airframe, offset, true), without = run(airframe, offset, false);
        int command_at = -1, surface_at = -1;
        const std::size_t n = with.command.size();
        for (std::size_t i = 0; i < n; ++i) {
            if (command_at < 0 && with.command[i] != without.command[i]) command_at = static_cast<int>(i) + 1;
            if (surface_at < 0 && with.surface[i] != without.surface[i]) surface_at = static_cast<int>(i) + 1;
        }
        // The size of the step at the servo input, taken shortly after it appears.
        const double size = with.command[static_cast<std::size_t>(command_at) + 1] - without.command[static_cast<std::size_t>(command_at) + 1];
        int at10 = -1, at50 = -1, at63 = -1;
        for (std::size_t i = 0; i < n; ++i) {
            const double moved = (with.surface[i] - without.surface[i]) / size;
            if (at10 < 0 && moved >= 0.10) at10 = static_cast<int>(i) + 1;
            if (at50 < 0 && moved >= 0.50) at50 = static_cast<int>(i) + 1;
            if (at63 < 0 && moved >= 0.632) at63 = static_cast<int>(i) + 1;
        }
        first_command.add(command_at), first_surface.add(surface_at), tenth.add(at10), half.add(at50), most.add(at63);
    }
    std::printf("%-44s %-8s | command changes after %4.1f ms (%2.0f..%2.0f) | surface at 10 %% after %5.1f (%2.0f..%2.0f), 50 %% after %5.1f (%2.0f..%2.0f), 63 %% after %5.1f ms (%2.0f..%2.0f)\n",
                what, name_of(airframe), first_command.mean(), first_command.low, first_command.high, tenth.mean(), tenth.low, tenth.high,
                half.mean(), half.low, half.high, most.mean(), most.low, most.high);
}

}  // namespace

int main() {
    std::printf("Delays in the simulator. Mean over the phases of the event against the simulator's clock (lowest..highest).\n");
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        report("stick step, pilot flies (20 phases)", a, stick_step, 20);
        report("gyro step, autopilot flies (10 phases)", a, gyro_step, 10);
    }
}
