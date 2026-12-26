// Probe E9: what the pilot's view does to the size of the glider. Runs the repository's own
// CameraRig::update and view_projection (simulator/src/scene.cpp compiles on Linux: it has no
// Windows or Direct3D code) with the glider placed at a chosen distance.
// Build (from the repository root):
//   g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/camera.cpp simulator/src/scene.cpp <the four libraries> -lm -o $WORK/E/camera
// Assumed desk: a 24-inch 16:9 monitor (picture 0.299 m high) seen from 0.60 m, full screen, 1080 lines.
// These two lengths are the only assumptions; change them at the top of main.
#include <cmath>
#include <cstdio>
#include "scene.h"

namespace {
// Screen position (-1..1) of a world point.
bool project(const Matrix &m, Float3 p, float &x, float &y) {
    const float v[4] = {p.x, p.y, p.z, 1};
    float out[4] = {0, 0, 0, 0};
    for (int j = 0; j < 4; ++j) {
        for (int k = 0; k < 4; ++k) out[j] += v[k] * m.m[k][j];
    }
    if (out[3] <= 0) return false;
    x = out[0] / out[3], y = out[1] / out[3];
    return true;
}
}  // namespace

int main() {
    const double screen_height_m = 0.299, eye_distance_m = 0.60, lines = 1080;
    const double screen_deg = 2 * rad_to_deg(std::atan(screen_height_m / 2 / eye_distance_m));
    std::printf("desk: picture %.3f m high seen from %.2f m = %.1f deg, %.0f lines, %.2f arcmin per line\n\n", screen_height_m, eye_distance_m,
                screen_deg, lines, screen_deg * 60 / lines);
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        Flight f;
        f.set_airframe(airframe);
        const double span = f.aircraft().config.span;
        std::printf("%s, span %.2f m, flying away from the pilot at 20 m height, wings level, seen from the pilot's position\n",
                    airframe == Airframe::Span50 ? "50 cm glider" : "EasyStar 3", span);
        std::printf("  distance_m  field_of_view_deg  span_on_screen_lines  span_at_the_eye_deg  real_glider_deg  magnification  looks_as_far_as_m  horizon_in_picture\n");
        for (const double north : {3.0, 5.0, 7.0, 10.0, 15.0, 20.0, 30.0, 40.0, 60.0, 80.0, 100.0, 150.0, 200.0, 300.0}) {
            AircraftState &s = const_cast<Aircraft &>(f.aircraft()).state;  // the probe places the glider
            s.position = vec3(north, 0, -20);
            s.attitude = quat_from_euler(0, 0, 0);
            CameraRig rig;  // fresh: jumps to the glider without smoothing
            const Camera camera = rig.update(f, View::Pilot, 0.016);
            const Matrix m = view_projection(camera, 16.0f / 9.0f);
            const Float3 centre = to_world(s.position);
            float x1, y1, x2, y2;
            const Float3 half{static_cast<float>(span / 2), 0, 0};  // wing tips: east and west of the centre
            project(m, centre + half, x1, y1);
            project(m, centre - half, x2, y2);
            const double on_screen = std::hypot((x1 - x2) * 16.0 / 9.0, static_cast<double>(y1 - y2)) / 2;  // share of the picture height
            const double eye_deg = rad_to_deg(2 * std::atan(on_screen * screen_height_m / 2 / eye_distance_m));
            const double distance = std::sqrt(static_cast<double>(dot(centre - camera.eye, centre - camera.eye)));
            const double real_deg = rad_to_deg(2 * std::atan(span / 2 / distance));
            // The horizon lies at eye level; it is in the picture if the view direction is within the half field of view of level.
            const double elevation = std::asin(static_cast<double>(camera.forward.y));
            const bool horizon = elevation < std::atan(static_cast<double>(camera.half_height));
            std::printf("  %8.1f    %8.1f           %8.1f              %8.2f            %8.2f        %6.2f        %8.1f          %s\n", distance,
                        rad_to_deg(2 * std::atan(static_cast<double>(camera.half_height))), on_screen * lines, eye_deg, real_deg, eye_deg / real_deg,
                        span / 2 / std::tan(deg_to_rad(eye_deg) / 2), horizon ? "yes" : "no");
        }
        std::printf("\n");
    }

    // A real flight: the test's climb to 30 m and one minute of an autopilot circle; field of view and distance over time.
    {
        Flight f(1);
        f.set_wind(2);
        Channels c{};
        c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
        f.set_channels(c);
        f.advance(3);
        c[ARM] = 1;
        f.set_channels(c);
        f.advance(0.1);
        f.launch();
        CameraRig rig;
        double below80 = 0, at_limit = 0, wide = 0, total = 0, far = 0;
        std::printf("hand launch and climb straight ahead at 50%% throttle (the climb of autopilot_test), 60 frames per second:\n   t_s  distance_m  height_m  field_of_view_deg\n");
        for (int i = 0; i < 60 * 40 && f.phase() == Phase::Flying; ++i) {
            const AircraftState &s = f.aircraft().state;
            c[THROTTLE] = 0.5;
            c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
            c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
            f.set_channels(c);
            f.advance(1.0 / 60);
            const Camera camera = rig.update(f, View::Pilot, 1.0 / 60);
            const double fov = rad_to_deg(2 * std::atan(static_cast<double>(camera.half_height)));
            const double d = std::hypot(std::hypot(s.position.x + 2.5, s.position.y + 0.5), -s.position.z - 1.7);
            total += 1;
            if (camera.half_height >= 0.55f) wide += 1;
            else if (camera.half_height <= 0.05f) at_limit += 1;
            else below80 += 1;
            if (d > 80) far += 1;
            if (i % 120 == 0) std::printf("  %5.1f   %7.1f   %6.1f     %6.1f\n", f.seconds_flown(), d, f.height(), fov);
        }
        std::printf("share of the first 40 s: full 57.6 deg view %.0f%%, zooming (glider drawn at constant size) %.0f%%, at the 5.7 deg limit %.0f%%\n",
                    100 * wide / total, 100 * below80 / total, 100 * at_limit / total);
    }
    return 0;
}
