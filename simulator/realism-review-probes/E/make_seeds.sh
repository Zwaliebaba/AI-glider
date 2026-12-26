#!/bin/sh
# Makes seeds.cpp from the repository's simulator/tests/autopilot_test.cpp. Changes, and nothing else:
#   - every fixed seed "Flight f(N);" becomes "Flight f(g_seed ? g_seed : N);"
#   - between() prints one machine-readable line per check instead of only the failures
#   - main() is replaced by a driver: seeds <scenario> <first seed> <last seed>
# Usage: sh make_seeds.sh /work/AI-glider
set -e
here=$(cd "$(dirname "$0")" && pwd)
src="$1/simulator/tests/autopilot_test.cpp"
{
  sed -n '1,/^int main(/p' "$src" | sed '$d' \
  | sed -e 's/^int failures = 0;/int failures = 0;\nunsigned g_seed = 0;\nconst char *g_tag = "";/' \
        -e 's/Flight f(\([0-9][0-9]*\));/Flight f(g_seed ? g_seed : \1);/' \
        -e 's/^    if (!ok || verbose) std::printf.*$/    std::printf("R\\t%s\\t%u\\t%s\\t%.6f\\t%g\\t%g\\t%d\\n", g_tag, g_seed, what, value, low, high, ok ? 1 : 0);/'
  cat <<'MAIN'
int main(int count, char **arguments) {
    if (count < 4) return 2;
    const std::string which = arguments[1];
    const unsigned first = static_cast<unsigned>(std::atoi(arguments[2])), last = static_cast<unsigned>(std::atoi(arguments[3]));
    static char tag[96];
    g_tag = tag;
#ifdef FLIGHT_X
    if (const char *v = std::getenv("X_DELAY")) Flight::x_delay_ms = std::atoi(v);
    if (const char *v = std::getenv("X_PWM")) Flight::x_pwm_period_ms = std::atoi(v);
    if (const char *v = std::getenv("X_LINK")) Flight::x_link_delay_ms = std::atoi(v);
    if (const char *v = std::getenv("X_SUBSTEPS")) Flight::x_substeps = std::atoi(v);
    if (const char *v = std::getenv("X_GNSS")) Sensors::x_gnss_delay_ms = static_cast<std::uint32_t>(std::atoi(v));
#endif
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        const char *name = airframe == Airframe::Span50 ? "50cm" : "EasyStar";
        for (unsigned seed = first; seed <= last; ++seed) {
            g_seed = seed;
            if (which == "holds") {
                for (const double wind : {0.0, 2.0, 4.0}) {
                    std::snprintf(tag, sizeof tag, "holds_%s_wind%.0f", name, wind);
                    holds(airframe, wind, seed);
                }
            } else if (which == "rescues") {
                std::snprintf(tag, sizeof tag, "rescues_%s_right", name);
                rescues(airframe, 0.5);
                std::snprintf(tag, sizeof tag, "rescues_%s_left", name);
                rescues(airframe, -0.5);
            } else if (which == "broken") {
                const Fault faults[] = {Fault::Gnss, Fault::Airspeed, Fault::Barometer, Fault::Compass};
                for (const Fault fault : faults) {
                    std::snprintf(tag, sizeof tag, "broken_%s_fault%d", name, static_cast<int>(fault));
                    broken_sensor(airframe, fault, true);
                }
            } else if (which == "radio") {
                std::snprintf(tag, sizeof tag, "radio_loss_%s", name);
                radio_loss(airframe);
                std::snprintf(tag, sizeof tag, "motor_failure_%s", name);
                motor_failure(airframe);
            } else if (which == "two") {
                std::snprintf(tag, sizeof tag, "two_broken_%s", name);
                two_broken_sensors(airframe);
            }
        }
    }
    return 0;
}
MAIN
} > "$here/seeds.cpp"
sed -i 's/^#include <cstring>/#include <cstring>\n#include <cstdlib>\n#include <string>/' "$here/seeds.cpp"
diff "$src" "$here/seeds.cpp" | head -60 || true
