# Makes x/: copies of simulator/src/{flight.h,flight.cpp,sensors.h,sensors.cpp} with probe knobs and
# no other change. With all knobs at their defaults the copy behaves exactly like the original.
#   Flight::x_delay_ms       pure delay between the supervisor's servo pulses and the servo (ms)
#   Flight::x_pwm_period_ms  servo pulse widths change only every so many ms (the real board: 20)
#   Flight::x_link_delay_ms  pure delay of the autopilot's frames on their way to the supervisor (ms)
#   Flight::x_substeps       airframe integration steps per millisecond
#   Flight::x_trace          prints the schedule for every millisecond
#   Sensors::x_gnss_delay_ms true latency of the satellite fixes (the estimator assumes 120 ms)
# Usage: python3 make_flight_x.py /work/AI-glider
import os, sys
repo = sys.argv[1]
here = os.path.dirname(os.path.abspath(__file__))
os.makedirs(os.path.join(here, "x"), exist_ok=True)

def patch(name, edits):
    text = open(os.path.join(repo, "simulator/src", name)).read()
    for old, new in edits:
        assert text.count(old) == 1, (name, old, text.count(old))
        text = text.replace(old, new)
    open(os.path.join(here, "x", name), "w").write(text)

patch("sensors.h", [
    ("    explicit Sensors(unsigned seed);\n",
     "    explicit Sensors(unsigned seed);\n    static inline std::uint32_t x_gnss_delay_ms = 120;  // probe knob: true latency of the satellite fixes\n"),
])
patch("sensors.cpp", [
    ("constexpr std::uint32_t kGnssPeriodMs = 100, kGnssDelayMs = 120, kSlowPeriodMs = 20;",
     "constexpr std::uint32_t kGnssPeriodMs = 100, kSlowPeriodMs = 20;"),
    ("        fixes_.push_back({now + kGnssDelayMs, fix});", "        fixes_.push_back({now + x_gnss_delay_ms, fix});"),
])
patch("flight.h", [
    ("    static constexpr double kLaunchHeight = 1.8;  // m, the pilot's hand\n",
     "    static constexpr double kLaunchHeight = 1.8;  // m, the pilot's hand\n"
     "    static inline int x_delay_ms = 0, x_pwm_period_ms = 0, x_link_delay_ms = 0, x_substeps = 1;\n"
     "    static inline bool x_trace = false;\n"),
    ("    std::uint32_t flown_ms_ = 0;\n",
     "    std::uint32_t flown_ms_ = 0;\n"
     "    std::deque<Controls> x_queue_;\n"
     "    Controls x_latched_{};\n"
     "    struct XFrame { std::uint32_t due; std::array<std::uint8_t, CRSF_CHANNELS_FRAME> bytes; };\n"
     "    std::deque<XFrame> x_frames_;\n"
     "    bool x_frame_sent_ = false, x_supervised_ = false;\n"),
])
patch("flight.cpp", [
    # the autopilot's frame may travel for a while
    ("        autopilot_frame(&autopilot_, wire);\n"
     "        CrsfFrame frame;\n"
     "        for (const std::uint8_t byte : wire) {\n"
     "            if (crsf_parser_feed(&autopilot_parser_, byte, &frame)) {\n"
     "                supervisor_autopilot_frame(&supervisor_, &frame, now_ms_);\n"
     "            }\n"
     "        }\n"
     "    }\n",
     "        autopilot_frame(&autopilot_, wire);\n"
     "        XFrame sent{now_ms_ + static_cast<std::uint32_t>(x_link_delay_ms), {}};\n"
     "        std::copy(std::begin(wire), std::end(wire), sent.bytes.begin());\n"
     "        x_frames_.push_back(sent);\n"
     "        x_frame_sent_ = true;\n"
     "    }\n"
     "    while (!x_frames_.empty() && x_frames_.front().due <= now_ms_) {\n"
     "        CrsfFrame frame;\n"
     "        for (const std::uint8_t byte : x_frames_.front().bytes) {\n"
     "            if (crsf_parser_feed(&autopilot_parser_, byte, &frame)) {\n"
     "                supervisor_autopilot_frame(&supervisor_, &frame, now_ms_);\n"
     "            }\n"
     "        }\n"
     "        x_frames_.pop_front();\n"
     "    }\n"),
    ("    output_ = supervisor_update(&supervisor_, kSupplyMv, now_ms_);\n",
     "    output_ = supervisor_update(&supervisor_, kSupplyMv, now_ms_);\n    x_supervised_ = true;\n"),
    ("    const double share = kStep / kServoLag;\n"
     "    controls_.elevator += (wanted_.elevator - controls_.elevator) * share;\n"
     "    controls_.aileron += (wanted_.aileron - controls_.aileron) * share;\n"
     "    controls_.rudder += (wanted_.rudder - controls_.rudder) * share;\n",
     "    Controls target = wanted_;\n"
     "    if (x_pwm_period_ms > 0) {\n"
     "        if (now_ms_ % static_cast<std::uint32_t>(x_pwm_period_ms) == 0) x_latched_ = wanted_;\n"
     "        target = x_latched_;\n"
     "    }\n"
     "    if (x_delay_ms > 0) {\n"
     "        x_queue_.push_back(target);\n"
     "        target = x_queue_.front();\n"
     "        if (x_queue_.size() > static_cast<std::size_t>(x_delay_ms)) x_queue_.pop_front();\n"
     "    }\n"
     "    const double share = kStep / kServoLag;\n"
     "    controls_.elevator += (target.elevator - controls_.elevator) * share;\n"
     "    controls_.aileron += (target.aileron - controls_.aileron) * share;\n"
     "    controls_.rudder += (target.rudder - controls_.rudder) * share;\n"),
    ("            else aircraft_step(&aircraft_, &controls_, wind(), kStep);\n",
     "            else for (int i = 0; i < x_substeps; ++i) aircraft_step(&aircraft_, &controls_, wind(), kStep / x_substeps);\n"),
    ("        sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, now_ms_, autopilot_);\n",
     "        const float x_before = autopilot_.output.elevator;\n"
     "        const std::uint32_t x_count = autopilot_.estimator.past_count;\n"
     "        sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, now_ms_, autopilot_);\n"
     "        if (x_trace) {\n"
     "            std::printf(\"  %8u  rate_q %+9.5f  imu+control %-3s  autopilot elevator -> pulse %7.2f  frame %-4s  supervisor %-3s  servo pulse %4u  wanted %+8.4f deg  surface %+8.4f deg\\n\",\n"
     "                        now_ms_, aircraft_.state.rates.y, autopilot_.estimator.past_count != x_count ? \"run\" : \"\",\n"
     "                        1500.5 - 500.0 * static_cast<double>(autopilot_.output.elevator), x_frame_sent_ ? \"sent\" : \"\", x_supervised_ ? \"run\" : \"\",\n"
     "                        static_cast<unsigned>(output_.servo_us[kElevatorServo]), rad_to_deg(wanted_.elevator), rad_to_deg(controls_.elevator));\n"
     "            (void)x_before;\n"
     "        }\n"
     "        x_frame_sent_ = x_supervised_ = false;\n"),
    ("#include <algorithm>\n", "#include <algorithm>\n#include <cstdio>\n"),
])
print("x/ written")
