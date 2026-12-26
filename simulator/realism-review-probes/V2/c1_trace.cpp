// Trace of one fallback flight: usage c1_trace airframe(0/1) wind seed
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include "flight.h"
static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
static Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1; c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}
int main(int argc, char **argv) {
    Airframe af = atoi(argv[1]) ? Airframe::EasyStar : Airframe::Span50;
    double wind = atof(argv[2]); unsigned seed = atoi(argv[3]);
    Flight f(seed); f.set_airframe(af); f.set_wind(wind);
    f.set_channels(neutral()); f.advance(0.5);
    Channels c = neutral(); c[ARM] = 1; f.set_channels(c); f.advance(0.1);
    f.launch();
    while (f.seconds_flown() < 20 && f.phase() == Phase::Flying) { f.set_channels(pilot(f, 0.6)); f.advance(0.02); }
    f.set_fault(Fault::Inertial); f.set_radio(false);
    for (int i = 0; i < 600 * 50 && f.phase() == Phase::Flying; ++i) {
        const AircraftState &s = f.aircraft().state;
        if (i % 25 == 0) std::printf("t %6.1f h %6.1f as %5.1f bank %6.1f pitch %6.1f yaw %7.1f sink %5.2f rud %.2f elev %.2f thr %.2f mode %d\n", f.seconds_flown(), f.height(), f.airspeed(),
            rad_to_deg(quat_roll(s.attitude)), rad_to_deg(quat_pitch(s.attitude)), rad_to_deg(quat_yaw(s.attitude)), s.velocity.z, rad_to_deg(f.controls().rudder), rad_to_deg(f.controls().elevator), f.controls().throttle, (int)f.supervisor().mode);
        f.advance(0.02);
    }
    std::printf("end: phase %d t %.1f sink %.2f\n", (int)f.phase(), f.seconds_flown(), f.touchdown().sink);
}
