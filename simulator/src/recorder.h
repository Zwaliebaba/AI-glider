// Writes one log file for every flight: what the flight computer knew, what was really true, and
// why each switch did or did not work. Opens in any spreadsheet.
#pragma once

#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <string>

#include "flight.h"

class Recorder {
public:
    explicit Recorder(std::filesystem::path folder) : folder_(std::move(folder)) {}

    // Call after every Flight::advance(). A file starts with the launch, but also holds the last
    // seconds before it.
    void step(const Flight &flight);

    const std::filesystem::path &folder() const { return folder_; }
    const std::filesystem::path &file() const { return file_; }  // the latest; empty without one
    bool failed() const { return failed_; }                      // the file cannot be written

private:
    // What the previous step looked like, to notice changes.
    struct Seen {
        SupervisorMode mode = MODE_WAITING;
        AutopilotStatus status = AUTOPILOT_ALIGNING;
        AutopilotTask task = TASK_HOLD;
        int next_point = 0;
        Fault fault = Fault::None;
        Phase phase = Phase::Ready;
        double wind = 0, rising_air = 0;
        bool armed = false, arm_switch = false, auto_switch = false, locked = false, radio = true;
        bool detour = false, blind = false;
        bool sensor[SENSOR_COUNT] = {};
    };

    void note(const std::string &event);
    void notice_changes(const Flight &flight);
    void open(const Flight &flight);
    void close();

    std::filesystem::path folder_, file_;
    std::ofstream out_;
    std::deque<std::string> before_launch_;
    std::string events_;  // since the last line
    Seen seen_;
    bool failed_ = false, done_ = false;
    std::uint32_t written_ms_ = 0, ended_ms_ = 0;
    Airframe airframe_ = Airframe::Span50;
};
