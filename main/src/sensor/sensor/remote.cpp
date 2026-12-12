#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <geographic_msgs/msg/geo_path.hpp>
#include <iomanip>
#include <mavros_msgs/msg/override_rc_in.hpp>
#include <mutex>
#include <optional>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <serial/serial.h>
#include <sstream>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <utility>
#include <vector>

#include "sensor/remote_protocol.hpp"

using namespace std::chrono_literals;
using remote_protocol::Mode;

class RemoteNode : public rclcpp::Node {
public:
    RemoteNode()
        : Node("remote_node")
        , buffer("") {

        // Parameter Declaration
        this->declare_parameter<std::string>("arduino.port", "/dev/ttyUSB0");
        this->declare_parameter<int>("arduino.baudrate", 115200);  // must equal BAUD in scripts/remote/remote.ino
        this->declare_parameter<double>("arduino.timeout_sec", 1.0);
        this->declare_parameter<double>("autopilot_timeout_sec", 0.5);
        this->declare_parameter<std::string>("waypoint.directory", "~/lss02_waypoints");
        this->declare_parameter<double>("waypoint.cooldown_sec", 3.0);
        this->declare_parameter<double>("waypoint.max_gps_age_sec", 2.0);

        // Parameter Setup
        load_parameter();

        // Serial Configuration. A missing Arduino is retried every second in read_and_publish,
        // so the node stays up (and keeps reporting the mode) until it is plugged in.
        connect_to_arduino();

        // Subscriber Initialization
        this->global_pos_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>("/mavros/global_position/global", rclcpp::SensorDataQoS(), std::bind(&RemoteNode::global_pos_callback, this, std::placeholders::_1));
        // In Auto, anything on rc/override comes from path_follower (we ignore our own messages).
        rclcpp::SubscriptionOptions others_only;
        others_only.ignore_local_publications = true;
        this->autopilot_sub = this->create_subscription<mavros_msgs::msg::OverrideRCIn>(
            "/mavros/rc/override", rclcpp::ServicesQoS(),
            [this](const mavros_msgs::msg::OverrideRCIn::SharedPtr) { this->autopilot_time = this->now(); },
            others_only);
        // GPS navigation drives the FCU in GUIDED via position setpoints instead
        // of /mavros/rc/override, so use this flag to avoid fighting it.
        this->gps_control_sub = this->create_subscription<std_msgs::msg::Bool>(
            "/robot/control/gps", rclcpp::ServicesQoS(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) { this->gps_control_active = msg->data; },
            others_only);

        // Publisher Initialization
        this->rc_override_pub = this->create_publisher<mavros_msgs::msg::OverrideRCIn>("/mavros/rc/override", rclcpp::ServicesQoS());
        this->reset_mission_pub = this->create_publisher<std_msgs::msg::Bool>("/mission/reset", rclcpp::ServicesQoS());
        this->arming_pub = this->create_publisher<std_msgs::msg::Bool>("/robot/arming", rclcpp::ServicesQoS());
        this->mode_pub = this->create_publisher<std_msgs::msg::Bool>("/robot/mode", rclcpp::ServicesQoS());
        this->setmode_pub = this->create_publisher<std_msgs::msg::String>("/robot/setmode", rclcpp::ServicesQoS());
        this->mode_name_pub = this->create_publisher<std_msgs::msg::String>("/robot/mode_name", rclcpp::ServicesQoS());
        // Latched, so a web page that connects later still gets the recorded points.
        this->recorded_pub = this->create_publisher<geographic_msgs::msg::GeoPath>("/robot/waypoints/recorded", rclcpp::QoS(1).reliable().transient_local());

        // Rate Timer Initialization
        this->last_frame_time = this->now();
        this->waypoint_fetch_time = this->now();
        this->loop_timer = this->create_wall_timer(20ms, std::bind(&RemoteNode::read_and_publish, this));
        RCLCPP_INFO(this->get_logger(), "REMOTE → node started");
    }

private:
    void load_parameter() {
        this->port = this->get_parameter("arduino.port").as_string();
        this->baudrate = this->get_parameter("arduino.baudrate").as_int();
this->link_timeout = this->get_parameter("arduino.timeout_sec").as_double();
        this->autopilot_timeout = this->get_parameter("autopilot_timeout_sec").as_double();
        this->waypoint_cooldown = this->get_parameter("waypoint.cooldown_sec").as_double();
        this->max_gps_age = this->get_parameter("waypoint.max_gps_age_sec").as_double();

        this->waypoints_dir = this->get_parameter("waypoint.directory").as_string();
        const char* home = std::getenv("HOME");
        if (!this->waypoints_dir.empty() && this->waypoints_dir[0] == '~' && home != nullptr) {
            this->waypoints_dir = std::string(home) + this->waypoints_dir.substr(1);
        }
    }

    void global_pos_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->current_position = *msg;
        this->position_time = this->now();
    }

    bool connect_to_arduino() {
        this->connect_time = this->now();
        this->buffer.clear();
        this->synced = false;
        try {
            this->ser.setPort(this->port);
            this->ser.setBaudrate(this->baudrate);
            serial::Timeout timeout = serial::Timeout::simpleTimeout(100);
            this->ser.setTimeout(timeout);
            this->ser.open();

            if (this->ser.isOpen()) {
                RCLCPP_INFO(this->get_logger(), "REMOTE → Arduino connected: %s @ %d", this->port.c_str(), this->baudrate);
                return true;
            }
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "REMOTE → Serial port open failed: %s (retrying)", this->port.c_str());
            return false;
        } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "REMOTE → Cannot open %s: %s (retrying)", this->port.c_str(), e.what());
            return false;
        }
    }

    bool is_valid_gps_position() {
        const double lat = this->current_position.latitude;
        const double lon = this->current_position.longitude;

        if (this->current_position.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
            return false;
        }
        // B-10: a GPS that stopped publishing would otherwise record its last, old position.
        if ((this->now() - this->position_time).seconds() > this->max_gps_age) {
            return false;
        }
        if (lat == 0.0 && lon == 0.0) {
            return false;
        }
        return lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0;
    }

    // Rewrites the whole file each time so it is always a loadable parameter file.
    void write_waypoints_file() {
        try {
            if (this->waypoints_file_path.empty()) {
                std::filesystem::create_directories(this->waypoints_dir);
                const auto time_t_now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
                std::stringstream name;
                name << "waypoints_" << std::put_time(std::localtime(&time_t_now), "%Y%m%d_%H%M%S") << ".yaml";
                this->waypoints_file_path = (std::filesystem::path(this->waypoints_dir) / name.str()).string();
                RCLCPP_INFO(this->get_logger(), "REMOTE → Recording waypoints to: %s", this->waypoints_file_path.c_str());
            }

            // Write a temp file and rename it, so a power cut mid-write never leaves a truncated route.
            const std::string tmp_path = this->waypoints_file_path + ".tmp";
            {
                std::ofstream file(tmp_path, std::ios::trunc);
                if (!file.is_open()) {
                    RCLCPP_ERROR(this->get_logger(), "REMOTE → Failed to open waypoints file: %s", tmp_path.c_str());
                    return;
}
                file << remote_protocol::format_waypoints_yaml(this->waypoints_list);
                file.flush();
                if (!file) {
                    RCLCPP_ERROR(this->get_logger(), "REMOTE → Failed to write waypoints file: %s", tmp_path.c_str());
                    return;
                }
            }
            std::filesystem::rename(tmp_path, this->waypoints_file_path);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "REMOTE → Error writing waypoints file: %s", e.what());
        }
    }

    void publish_recorded() {
        auto msg = geographic_msgs::msg::GeoPath();
        msg.header.stamp = this->now();
        msg.header.frame_id = "wgs84";
        for (const auto& wp : this->waypoints_list) {
            auto pose = geographic_msgs::msg::GeoPoseStamped();
            pose.header = msg.header;
            pose.pose.position.latitude = wp.first;
            pose.pose.position.longitude = wp.second;
            msg.poses.push_back(pose);
        }
        this->recorded_pub->publish(msg);
    }

    void waypoint_fetcher(int part) {
        std::lock_guard<std::mutex> lock(this->mutex);

        if (part <= 1500) {
            // Switch low: arm the edge trigger so the next low->high transition records one point.
            this->waypoint_armed = true;
            return;
        }

        if (!this->waypoint_armed) {
            // Already recorded on this press (or switch started high); return switch low first.
            return;
        }

        if (!is_valid_gps_position()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "REMOTE → Cannot fetch waypoint: no valid GPS position");
            return;
        }

        const auto current_time = this->now();
        if ((current_time - this->waypoint_fetch_time).seconds() < this->waypoint_cooldown) {
            return;
        }

        this->waypoints_list.emplace_back(this->current_position.latitude, this->current_position.longitude);
        this->waypoint_fetch_time = current_time;
        this->waypoint_armed = false;
        write_waypoints_file();
        publish_recorded();

        RCLCPP_INFO(this->get_logger(), "REMOTE → Fetched waypoint_%zu: (%.8f, %.8f)", this->waypoints_list.size() - 1, this->current_position.latitude, this->current_position.longitude);
    }

    void mode_switcher(int part) {
        const Mode mode = remote_protocol::mode_from_pwm(part);

        // After start or a lost link, Auto only counts once the switch has left Auto,
        // so the boat never drives off on a stale switch position.
        if (mode != Mode::Auto) {
            this->auto_allowed = true;
        } else if (!this->auto_allowed) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "REMOTE → AUTO ignored: move the mode switch out of Auto first");
            return;
        }

        if (this->current_mode.has_value() && *this->current_mode == mode) {
            return;
        }

        auto msg_str = std_msgs::msg::String();
        auto msg_bool = std_msgs::msg::Bool();

        // Manual/Neutral are stick/override modes. In Auto the planner chooses the
        // FCU mode (GUIDED for waypoints, MANUAL for vision), so do not force
        // MANUAL here or it fights the planner's GUIDED request.
        if (mode != Mode::Auto) {
            msg_str.data = "MANUAL";
            this->setmode_pub->publish(msg_str);
        }

        if (mode == Mode::Neutral) {
            msg_bool.data = true;
            this->reset_mission_pub->publish(msg_bool);
        }

        msg_bool.data = (mode == Mode::Auto);
        this->mode_pub->publish(msg_bool);
        if (mode == Mode::Auto) {
            this->autopilot_time = this->now(); // give path_follower its timeout to start driving
        }

        this->current_mode = mode;
        publish_mode_name();
        RCLCPP_INFO(this->get_logger(), "REMOTE → Mode switch: %s", mode == Mode::Manual ? "MANUAL" : (mode == Mode::Neutral ? "NEUTRAL (mission reset)" : "AUTO"));
    }

    void arming_switcher(int part) {
        const bool arm = part > 1500;
// Same rule as Auto: after start or a lost link, arming only counts once the
        // switch has been seen at disarm, so a reboot never arms the boat by itself.
        if (!arm) {
            this->arm_allowed = true;
        } else if (!this->arm_allowed) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "REMOTE → ARM ignored: move the arm switch to disarm first");
            return;
        }

        if (this->current_arming.has_value() && *this->current_arming == arm) {
            return;
        }

        auto msg_bool = std_msgs::msg::Bool();
        msg_bool.data = arm;
        this->arming_pub->publish(msg_bool);
        this->current_arming = arm;
        RCLCPP_INFO(this->get_logger(), "REMOTE → Requesting %s command...", arm ? "ARMING" : "DISARMING");
    }

    void remote_control(int yaw, int pitch, int throttle, int lateral) {
        this->rc_override.channels.fill(65535);
        this->rc_override.channels[0] = yaw;
        this->rc_override.channels[1] = pitch;
        this->rc_override.channels[2] = throttle;
        this->rc_override.channels[3] = lateral;
        this->rc_override_pub->publish(this->rc_override);
    }

    // The frame is CH1..CH10 of the transmitter in order (scripts/remote/README.md):
    // CH5 mode (2-position switch: Manual/Auto), CH6 waypoint record, CH8 arm;
    // CH1/CH2/CH3/CH4 = steering, pitch, throttle, lateral.
    void process_frame(const remote_protocol::Frame& frame) {
        mode_switcher(frame[4]);
        arming_switcher(frame[7]);

        if (this->current_mode.has_value() && *this->current_mode != Mode::Auto) {
            waypoint_fetcher(frame[5]);
        } else {
            // Never record waypoints while in Auto (or before mode is known), and require
            // CH6 to be seen low again before recording so mode switching cannot trigger it.
            std::lock_guard<std::mutex> lock(this->mutex);
            this->waypoint_armed = false;
        }

        if (!this->current_mode.has_value()) {
            return;
        }
        if (*this->current_mode == Mode::Manual) {
            remote_control(frame[0], frame[1], frame[2], frame[3]);
        } else if (*this->current_mode == Mode::Neutral) {
            remote_control(1500, 1500, 1500, 1500);
        } else if (this->gps_control_active) {
            // GPS navigation drives the FCU in GUIDED via setpoints, not rc
            // override. Stay silent so we don't fight the guided target.
        } else if ((this->now() - this->autopilot_time).seconds() > this->autopilot_timeout) {
            // Auto, but the override source has gone quiet (crashed?): its last
            // command would stay on the FCU. Hold neutral until it is back or the
            // switch moves.
            remote_control(1500, 1500, 1500, 1500);
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "REMOTE → No override from path_follower in Auto: holding neutral");
        }
        // Otherwise Auto: silent, the navigation node owns /mavros/rc/override.
    }

    // No valid frame for a while: the operator can no longer take over, so leave Auto.
    void check_link() {
        if (!this->link_ok || (this->now() - this->last_frame_time).seconds() <= this->link_timeout) {
            return;
        }
        this->link_ok = false;
        this->auto_allowed = false;
        this->arm_allowed = false;
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->waypoint_armed = false;
        }
        this->current_mode.reset();

        // Nobody publishes override while the link is down, so the last stick values
        // would stay on the FCU until RC_OVERRIDE_TIME runs out. Stop the boat instead.
        remote_control(1500, 1500, 1500, 1500);

        auto msg_bool = std_msgs::msg::Bool();
        msg_bool.data = false;
        this->mode_pub->publish(msg_bool);
        publish_mode_name();
        RCLCPP_ERROR(this->get_logger(), "REMOTE → No data from Arduino for %.1f s: Auto disabled", this->link_timeout);
    }
// For the web page: /robot/mode is only a bool, which cannot tell Manual from Neutral.
    void publish_mode_name() {
        auto msg = std_msgs::msg::String();
        if (!this->current_mode.has_value()) {
            msg.data = "unknown";
        } else {
            msg.data = *this->current_mode == Mode::Manual ? "manual" : (*this->current_mode == Mode::Neutral ? "neutral" : "auto");
        }
        this->mode_name_pub->publish(msg);
    }

    // /robot/mode is volatile: repeat it so a node that starts later still learns the mode.
    void publish_mode_heartbeat() {
        if (++this->heartbeat_ticks < 50) {
            return;
        }
        this->heartbeat_ticks = 0;

        auto msg_bool = std_msgs::msg::Bool();
        msg_bool.data = this->current_mode.has_value() && *this->current_mode == Mode::Auto;
        this->mode_pub->publish(msg_bool);
        publish_mode_name();
    }

    void read_and_publish() {
        publish_mode_heartbeat();

        if (!this->ser.isOpen()) {
            if ((this->now() - this->connect_time).seconds() >= 1.0) {
                connect_to_arduino();
            }
        } else {
            try {
                const size_t available = this->ser.available();
                if (available > 0) {
                    this->buffer += this->ser.read(available);
                }
            } catch (const std::exception& e) {
                // Usually the USB cable came out. Close and reopen; check_link() below
                // handles the missing frames (Auto off, neutral) in the meantime.
                RCLCPP_ERROR(this->get_logger(), "REMOTE → Serial port lost: %s (reconnecting)", e.what());
                try {
                    this->ser.close();
                } catch (const std::exception&) {
                }
            }
        }

        std::optional<remote_protocol::Frame> frame;
        const auto line = remote_protocol::take_latest_line(this->buffer);
        if (line.has_value()) {
            if (!this->synced) {
                // The first line after connecting may have started mid-frame.
                this->synced = true;
            } else {
                frame = remote_protocol::parse_frame(*line);
            }
        }

        if (!frame.has_value()) {
            check_link();
            return;
        }

        this->last_frame_time = this->now();
        this->link_ok = true;
        process_frame(*frame);
    }

    // Publisher Declaration
    rclcpp::Publisher<mavros_msgs::msg::OverrideRCIn>::SharedPtr rc_override_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reset_mission_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arming_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr mode_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr setmode_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_name_pub;
    rclcpp::Publisher<geographic_msgs::msg::GeoPath>::SharedPtr recorded_pub;

    // Subscriber Declaration
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr global_pos_sub;
    rclcpp::Subscription<mavros_msgs::msg::OverrideRCIn>::SharedPtr autopilot_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gps_control_sub;

    // Rate Timer Declaration
    rclcpp::TimerBase::SharedPtr loop_timer;

    // Mutex Declaration
    std::mutex mutex;

    // Serial Declaration
    serial::Serial ser;
    std::string port;
    int baudrate;
    std::string buffer;

    // Variable Declarations
    sensor_msgs::msg::NavSatFix current_position;
    rclcpp::Time position_time{0, 0, RCL_ROS_TIME}; // time 0: no fix seen yet, so it reads as stale
    double max_gps_age;
    mavros_msgs::msg::OverrideRCIn rc_override;
    std::vector<std::pair<double, double>> waypoints_list;
    std::string waypoints_dir;
    std::string waypoints_file_path;
    rclcpp::Time waypoint_fetch_time;
    rclcpp::Time last_frame_time;
    rclcpp::Time connect_time { 0, 0, RCL_ROS_TIME };
    rclcpp::Time autopilot_time { 0, 0, RCL_ROS_TIME };
    double link_timeout;
    double autopilot_timeout;
    double waypoint_cooldown;
// Variable Initialization
    std::optional<Mode> current_mode;
    std::optional<bool> current_arming;
    bool synced = false;
    bool link_ok = false;
    bool auto_allowed = false;
    bool arm_allowed = false;
    bool waypoint_armed = false;
    bool gps_control_active = false;
    int heartbeat_ticks = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RemoteNode>();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}