// Flies short flights and reads the log files back.
#include <sstream>
#include <vector>

#include "fly.h"
#include "recorder.h"

namespace {

struct LogFile {
    std::vector<std::string> names;
    std::vector<std::vector<std::string>> lines;

    std::string at(std::size_t line, const std::string &name) const {
        for (std::size_t i = 0; i < names.size(); ++i) {
            if (names[i] == name) return lines[line][i];
        }
        return {};
    }
    bool has_event(const std::string &text) const {
        for (const auto &line : lines) {
            if (line.back().find(text) != std::string::npos) return true;
        }
        return false;
    }
};

std::vector<std::string> split(const std::string &line) {
    std::vector<std::string> parts;
    std::string part;
    std::istringstream in(line);
    while (std::getline(in, part, ',')) parts.push_back(part);
    if (!line.empty() && line.back() == ',') parts.emplace_back();
    return parts;
}

LogFile read(const std::filesystem::path &path) {
    LogFile log;
    std::ifstream in(path);
    std::string line;
    std::getline(in, line);
    log.names = split(line);
    while (std::getline(in, line)) log.lines.push_back(split(line));
    return log;
}

void advance(Flight &f, Recorder &recorder, double seconds) {
    for (int i = 0; i < seconds * 60; ++i) {
        f.advance(1.0 / 60);
        recorder.step(f);
    }
}

}  // namespace

int main() {
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ai-glider-recorder-test";
    std::filesystem::remove_all(folder);
    Flight f(3);
    Recorder recorder(folder);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    const auto set = [&](Channel channel, double value) {
        c[channel] = value;
        f.set_channels(c);
        advance(f, recorder, 0.5);
    };
    advance(f, recorder, 60);
    check("no file without a flight", recorder.file().empty() && !std::filesystem::exists(folder));
    set(AUTOPILOT, 1);
    set(AUTOPILOT, -1);
    set(THROTTLE, 0.7);
    set(ARM, 1);
    set(ARM, -1);
    set(THROTTLE, -1);
    set(ARM, 1);
    c[THROTTLE] = 0.5;
    f.launch();
    while (f.height() < 20 && f.phase() == Phase::Flying) {
        const AircraftState &s = f.aircraft().state;
        c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        f.set_channels(c);
        advance(f, recorder, 1.0 / 60);
    }
    c[YAW] = c[PITCH] = 0;
    set(AUTOPILOT, 1);
    check("the autopilot flies", f.supervisor().mode == MODE_AUTOPILOT);
    set(ARM, -1);
    set(ARM, 1);
    f.set_radio(false);
    f.set_fault(Fault::Compass);
    advance(f, recorder, 200);
    check("landed", f.phase() == Phase::Landed);
    check("written without errors", !recorder.failed());

    const LogFile log = read(recorder.file());
    check("starts before the launch", log.lines.size() > 400 && log.at(0, "phase") == "0");
    check("ends after the landing", log.at(log.lines.size() - 1, "phase") == "2");
    bool complete = true;
    for (const auto &line : log.lines) complete = complete && line.size() == log.names.size();
    check("every line has all columns", complete);
    between("lines per second", static_cast<double>(log.lines.size() - 1) /
                                    (std::stod(log.lines.back()[0]) - std::stod(log.lines[0][0])), 19, 20.5);
    const std::size_t middle = log.lines.size() / 2;
    between("estimated height near the true one, m",
            std::stod(log.at(middle, "est_height_m")) - std::stod(log.at(middle, "true_height_m")), -3, 3);
    for (const char *event :
         {"auto refused: not flying", "motor armed", "launched", "motor disarmed", "arming refused: throttle at",
          "control: autopilot (switch)", "arming refused: the autopilot is flying", "radio lost", "broken on purpose: compass silent",
          "flight computer stops using compass", "landed at"}) {
        const bool found = log.has_event(event);
        if (!found) std::printf("missing: %s\n", event);
        check("event is logged", found);
    }

    // The next flight gets its own file.
    const std::filesystem::path first = recorder.file();
    f.set_radio(true);
    f.reset();
    set(ARM, -1);
    advance(f, recorder, 1);
    f.launch();
    advance(f, recorder, 30);
    check("a file for each flight", recorder.file() != first && read(recorder.file()).lines.size() > 50);
    check("without lines of the previous flight", read(recorder.file()).at(0, "phase") == "0");
    std::filesystem::remove_all(folder);

    std::printf("%d failures\n", failures);
    return failures != 0;
}
