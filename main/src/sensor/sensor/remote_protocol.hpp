#pragma once

#include <array>
#include <cstdio>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// Arduino RC receiver protocol: one line of 10 space-separated integers.
// No ROS and no serial port here so it can be unit tested.
namespace remote_protocol {

constexpr size_t kFieldCount = 10;
constexpr size_t kMaxBuffer = 4096;
constexpr int kPwmMin = 800;
constexpr int kPwmMax = 2200;

// The line is CH1..CH10 of the transmitter, in order. Columns: 0 yaw, 1 pitch,
// 2 throttle, 3 lateral, 4 mode, 5 waypoint record, 7 arming. Columns 6, 8, 9 are unused.
using Frame = std::array<int, kFieldCount>;

enum class Mode { Manual,
    Neutral,
    Auto };

// Drops every complete line from the buffer and returns the newest one,
// so a backlog never delays the sticks. An unterminated tail stays buffered.
inline std::optional<std::string> take_latest_line(std::string& buffer) {
    const size_t last = buffer.rfind('\n');
    if (last == std::string::npos) {
        if (buffer.size() > kMaxBuffer) {
            buffer.clear();
        }
        return std::nullopt;
    }
    const size_t prev = (last == 0) ? std::string::npos : buffer.rfind('\n', last - 1);
    const size_t begin = (prev == std::string::npos) ? 0 : prev + 1;
    std::string line = buffer.substr(begin, last - begin);
    buffer.erase(0, last + 1);
    return line;
}

inline bool is_used_column(size_t index) {
    return index != 6 && index != 8 && index != 9;
}

// Exactly 10 integers, used columns within a plausible PWM range; anything else is rejected.
inline std::optional<Frame> parse_frame(const std::string& line) {
    std::istringstream iss(line);
    Frame frame {};
    size_t count = 0;
    int value = 0;
    while (iss >> value) {
        if (count == kFieldCount) {
            return std::nullopt;
        }
        if (is_used_column(count) && (value < kPwmMin || value > kPwmMax)) {
            return std::nullopt;
        }
        frame[count++] = value;
    }
    // Extraction must have stopped at the end of the line, not at a bad token.
    if (count != kFieldCount || !iss.eof()) {
        return std::nullopt;
    }
    return frame;
}

inline Mode mode_from_pwm(int pwm) {
    if (pwm <= 1400) {
        return Mode::Manual;
    }
    if (pwm < 1600) {
        return Mode::Neutral;
    }
    return Mode::Auto;
}

// Parameter file for path_follower: pass it as waypoints:=<file> at launch.
inline std::string format_waypoints_yaml(const std::vector<std::pair<double, double>>& waypoints) {
    std::string yaml = "/path_follower:\n"
                       "  ros__parameters:\n"
                       "    navigation:\n"
                       "      waypoints:\n"
                       "        count: "
        + std::to_string(waypoints.size()) + "\n";

    for (size_t i = 0; i < waypoints.size(); ++i) {
        char entry[160];
        std::snprintf(entry, sizeof(entry),
            "        waypoint_%zu:\n"
            "          latitude: %.8f\n"
            "          longitude: %.8f\n",
            i, waypoints[i].first, waypoints[i].second);
        yaml += entry;
    }
    return yaml;
}

} // namespace remote_protocol
