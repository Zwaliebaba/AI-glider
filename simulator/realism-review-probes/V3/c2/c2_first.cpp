// Verifier 3, claim 2: which random draw lands in which component, per compiler.
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <random>
#define private public
#include "sensors.h"
#undef private
int main() {
    for (unsigned seed : {1u, 2u, 3u}) {
        // Flight(seed) constructs Sensors(seed + 1); print both conventions.
        std::mt19937 r(seed);
        std::normal_distribution<double> n;
        const double a = n(r), b = n(r), c = n(r);
        Sensors s(seed);
        const double k = deg_to_rad(0.5);
        std::printf("Sensors(%u): draws in order      %+.6f %+.6f %+.6f\n", seed, a, b, c);
        std::printf("            gyro offset / 0.5deg %+.6f %+.6f %+.6f   (x y z)\n", s.gyro_offset_.x / k, s.gyro_offset_.y / k, s.gyro_offset_.z / k);
    }
#if defined(__clang__)
    std::printf("compiler: clang %s", __clang_version__);
#else
    std::printf("compiler: gcc %s", __VERSION__);
#endif
#if defined(_LIBCPP_VERSION)
    std::printf(", libc++ %d\n", _LIBCPP_VERSION);
#else
    std::printf(", libstdc++ %d\n", __GLIBCXX__);
#endif
}
