# Makes fixed/: copies of simulator/src/{flight.h,flight.cpp,sensors.h,sensors.cpp} with the proposed
# change of finding E1 and nothing else: a normal generator that is the same on every compiler and
# library, and random draws in separate statements so their order is fixed.
# Usage: python3 make_fixed.py /work/AI-glider
import os, sys
repo = sys.argv[1]
here = os.path.dirname(os.path.abspath(__file__))
os.makedirs(os.path.join(here, "fixed"), exist_ok=True)

def patch(name, edits):
    text = open(os.path.join(repo, "simulator/src", name)).read()
    for old, new in edits:
        assert text.count(old) == 1, (name, old, text.count(old))
        text = text.replace(old, new)
    open(os.path.join(here, "fixed", name), "w").write(text)

patch("flight.h", [])
patch("sensors.h", [
    ("enum class Fault {",
     "// The same numbers on every compiler and standard library: the standard fixes mt19937, but not\n"
     "// std::normal_distribution. Marsaglia's polar method; each draw is its own statement.\n"
     "inline double portable_normal(std::mt19937 &random) {\n"
     "    for (;;) {\n"
     "        const double u = (static_cast<double>(random()) + 0.5) * (2.0 / 4294967296.0) - 1;\n"
     "        const double v = (static_cast<double>(random()) + 0.5) * (2.0 / 4294967296.0) - 1;\n"
     "        const double s = u * u + v * v;\n"
     "        if (s < 1) return u * std::sqrt(-2 * std::log(s) / s);\n"
     "    }\n"
     "}\n\n"
     "enum class Fault {"),
    ("#include <array>", "#include <array>\n#include <cmath>"),
    ("double noise(double size) { return size * normal_(random_); }",
     "double noise(double size) { return size * portable_normal(random_); }"),
    ("Vec3 noise3(double size) { return vec3(noise(size), noise(size), noise(size)); }",
     "Vec3 noise3(double size) {\n        const double x = noise(size);\n        const double y = noise(size);\n        const double z = noise(size);\n        return vec3(x, y, z);\n    }"),
    ("    std::normal_distribution<double> normal_;\n", ""),
])
patch("sensors.cpp", [
    ("        gnss_wander_ = vec3_add(vec3_scale(gnss_wander_, 1 - fade), vec3(noise(1.2 * kick), noise(1.2 * kick), noise(2.5 * kick)));",
     "        const double north = noise(1.2 * kick);\n        const double east = noise(1.2 * kick);\n        const double down = noise(2.5 * kick);\n"
     "        gnss_wander_ = vec3_add(vec3_scale(gnss_wander_, 1 - fade), vec3(north, east, down));"),
    ("        const Vec3 velocity = vec3_add(s.velocity, vec3(noise(0.08), noise(0.08), noise(0.15)));",
     "        const double vn = noise(0.08);\n        const double ve = noise(0.08);\n        const double vd = noise(0.15);\n"
     "        const Vec3 velocity = vec3_add(s.velocity, vec3(vn, ve, vd));"),
])
patch("flight.cpp", [
    ("    std::normal_distribution<double> normal;\n", ""),
    ("    gust_.x += -gust_.x * fade + 0.20 * kick * normal(random_);", "    gust_.x += -gust_.x * fade + 0.20 * kick * portable_normal(random_);"),
    ("    gust_.y += -gust_.y * fade + 0.20 * kick * normal(random_);", "    gust_.y += -gust_.y * fade + 0.20 * kick * portable_normal(random_);"),
    ("    gust_.z += -gust_.z * fade + 0.08 * kick * normal(random_);", "    gust_.z += -gust_.z * fade + 0.08 * kick * portable_normal(random_);"),
])
print("fixed/ written")
