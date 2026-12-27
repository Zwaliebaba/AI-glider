// Measures how well the glider avoids obstacles, in many random woods. Not a test: it judges nothing.
//
//   obstacle_study [flights] [part]     parts: rows, woods, masts, view, lens, sight, picture, trees
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <numbers>
#include <string>
#include <thread>

#include "low_flight.h"

namespace {

constexpr Airframe kGlider = Airframe::Span50;
int flights = 100;

struct Sum {
    int flights = 0, hits = 0, crashes = 0, detours = 0, reached = 0, outside = 0;
    double seconds = 0, metres = 0, least_room = 1e9;
};

// Every seed is another wood and other gusts. The same seeds return for every setting.
Sum many(const std::function<LowFlight(unsigned)> &fly) {
    Sum sum;
    std::mutex lock;
    std::atomic<int> next = 1;
    std::vector<std::thread> workers;
    for (unsigned i = 0; i < std::max(1u, std::thread::hardware_concurrency()); ++i) {
        workers.emplace_back([&] {
            for (int seed = next++; seed <= flights; seed = next++) {
                const LowFlight one = fly(static_cast<unsigned>(seed));
                const std::lock_guard guard(lock);
                ++sum.flights;
                sum.hits += one.hit;
                sum.crashes += one.crashed;
                sum.detours += one.detours;
                sum.reached += one.reached;
                sum.outside += one.least_room < 0;
                sum.seconds += one.seconds;
                sum.metres += one.metres;
                sum.least_room = std::min(sum.least_room, one.least_room);
            }
        });
    }
    for (std::thread &worker : workers) worker.join();
    return sum;
}

struct Wood {
    double wind = 0, density = 10;
    const CameraQuality *camera = nullptr;
    double bare_trunk = 0.2;
    bool masts = false;
};

LowFlight fly_wood(const Wood &w, unsigned seed) {
    Channels sticks;
    Flight f = low_on_route(kGlider, w.wind, seed, sticks, w.camera);
    std::vector<Obstacle> wood = make_wood(seed, 20, 290, -140, 140, w.density, 14);
    for (Obstacle &o : wood) {
        o.bare_trunk = w.bare_trunk;
        if (w.masts) o = {Obstacle::Kind::Mast, o.north, o.east, o.height, 0.15};
    }
    f.set_obstacles(away_from(f, wood));
    return fly_low(f, 180);
}

LowFlight fly_at_row(double wind, double angle, const CameraQuality *camera, unsigned seed) {
    Channels sticks;
    Flight f = at_a_row(kGlider, wind, seed, camera, angle, sticks);
    return fly_low(f, 25);
}

std::string text(const char *pattern, auto... values) {
    char out[120];
    std::snprintf(out, sizeof out, pattern, values...);
    return out;
}

void print(const std::string &what, const Sum &s) {
    std::printf("%-44s hit %3d of %3d, one per %5.1f km | ground %d | waypoints %4.1f | detours %4.1f per min | left the area %2d, by %3.0f m\n",
                what.c_str(), s.hits, s.flights, s.metres / 1000 / std::max(1, s.hits), s.crashes, static_cast<double>(s.reached) / s.flights,
                60 * s.detours / s.seconds, s.outside, std::max(0.0, -s.least_room));
    std::fflush(stdout);
}

void woods(const std::string &what, const Wood &w) {
    print(text("%s, wind %.1f", what.c_str(), w.wind), many([&](unsigned seed) { return fly_wood(w, seed); }));
}

// The same wood, calm and in wind, with one property of the camera changed.
void vary(const char *what, std::initializer_list<double> values, double CameraQuality::*field) {
    for (const double value : values) {
        CameraQuality c;
        c.*field = value;
        for (const double wind : {0.0, 3.0}) woods(text("%s %.2f", what, value), {wind, 10, &c});
    }
}

}  // namespace

int main(int count, char **arguments) {
    if (count > 1) flights = std::atoi(arguments[1]);
    const std::string part = count > 2 ? arguments[2] : "all";
    const auto wanted = [&](const char *name) { return part == "all" || part == name; };
    const CameraQuality normal;
    if (wanted("rows")) {
        for (const double wind : {0.0, 3.0}) {
            print(text("row of trees, no camera, wind %.1f", wind), many([&](unsigned s) { return fly_at_row(wind, 0, nullptr, s); }));
            for (const double angle : {0.0, 30.0}) {
                print(text("row of trees at %.0f deg, wind %.1f", angle, wind), many([&](unsigned s) { return fly_at_row(wind, angle, &normal, s); }));
            }
        }
    }
    if (wanted("woods")) {
        for (const double wind : {0.0, 1.5, 3.0}) {
            woods("open field", {wind, 0, &normal});
            for (const double density : {5.0, 10.0, 20.0}) {
                if (wind != 1.5) woods(text("%.0f trees per hectare, no camera", density), {wind, density, nullptr});
                woods(text("%.0f trees per hectare", density), {wind, density, &normal});
            }
        }
    }
    if (wanted("masts")) woods("masts of 30 cm", {0, 10, &normal, 0.2, true});
    if (wanted("view")) vary("view deg", {50, 63, 80, 100, 120}, &CameraQuality::view);
    if (wanted("lens")) {
        // With the same pixels a wider lens makes a tree smaller, so the network recognises it later. How
        // far the network sees with the normal lens is a guess, so this tries two distances.
        for (const double sight : {50.0, 80.0}) {
            for (const double view : {63.0, 80.0, 100.0, 116.0}) {
                CameraQuality c;
                const auto half_width = [](double degrees) { return std::tan(degrees * std::numbers::pi / 360); };
                c.sight = sight * half_width(c.view) / half_width(view);
                c.view = view;
                for (const double wind : {0.0, 3.0}) woods(text("lens %.0f deg, sight %.0f m", c.view, c.sight), {wind, 10, &c});
            }
        }
    }
    if (wanted("sight")) vary("sight m", {20, 30, 40, 50, 70, 100}, &CameraQuality::sight);
    if (wanted("picture")) {
        vary("pictures per s", {5, 10, 20}, &CameraQuality::pictures);
        vary("delay s", {0.08, 0.2, 0.4}, &CameraQuality::delay);
        vary("overlooked", {0, 0.1, 0.3, 0.6}, &CameraQuality::missed);
        vary("edge cells", {0, 1, 2, 4}, &CameraQuality::edge);
        vary("false alarms per min", {0, 6, 30, 120}, &CameraQuality::false_alarms);
    }
    if (wanted("trees")) {
        vary("ground higher by m", {-4, -2, 2, 4}, &CameraQuality::ground_error);
        for (const double share : {0.1, 0.35, 0.5}) {
            for (const double wind : {0.0, 3.0}) woods(text("leaves start at %.0f%% of the height", 100 * share), {wind, 10, &normal, share});
        }
    }
    return 0;
}
