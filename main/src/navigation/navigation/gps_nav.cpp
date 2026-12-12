#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <chrono>
#include <mavros_msgs/msg/override_rc_in.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <string>
#include <vector>

using namespace std::chrono_literals;

struct WayPoint {
    double latitude;
    double longitude;
    double altitude;
};

class PID {
public:
    PID(rclcpp::Clock::SharedPtr clock, double kp, double ki, double kd, double min_output, double max_output)
        : clock(clock)
        , kp(kp)
        , ki(ki)
        , kd(kd)
        , min_output(min_output)
        , max_output(max_output) {
        reset();
    }

    void reset() {
        const double current_time = this->clock->now().nanoseconds() / 1e9;
        this->prev_time = current_time;
        this->prev_error = 0.0;
        this->integral = 0.0;
    }

    bool matches(double kp_in, double ki_in, double kd_in, double min_in, double max_in) const {
        return this->kp == kp_in && this->ki == ki_in && this->kd == kd_in &&
               this->min_output == min_in && this->max_output == max_in;
    }

    double compute(double error) {
        const double current_time = this->clock->now().nanoseconds() / 1e9;
        const double dt = std::max(current_time - this->prev_time, 1e-6);

        this->integral += error * dt;
        if (this->ki > 0.0) {
            const double max_integral = (this->max_output - this->min_output) / (2.0 * this->ki);
            this->integral = std::max(-max_integral, std::min(max_integral, this->integral));
        }
        const double derivative = (error - this->prev_error) / dt;

        double output = this->kp * error + this->ki * this->integral + this->kd * derivative;
        output = std::max(this->min_output, std::min(this->max_output, output));

        this->prev_error = error;
        this->prev_time = current_time;

        return output;
    }

private:
    rclcpp::Clock::SharedPtr clock;
    double kp, ki, kd;
    double min_output, max_output;
    double prev_time, prev_error, integral;
};

class GPSNavigation : public rclcpp::Node {
public:
    GPSNavigation(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
        : Node("gps_navigation", rclcpp::NodeOptions(options)
            .allow_undeclared_parameters(true)) {

        // Waypoint Parameter Declaration (single custom trajectory)
        this->declare_parameter<double>("navigation.radius", 2.0);
        this->declare_parameter<int>("navigation.waypoints_custom.count", 0);

        int count = this->get_parameter("navigation.waypoints_custom.count").as_int();

        for (int i = 0; i < count; ++i) {
            this->declare_parameter<double>("navigation.waypoints_custom.waypoint_" + std::to_string(i) + ".latitude", 0.0);
            this->declare_parameter<double>("navigation.waypoints_custom.waypoint_" + std::to_string(i) + ".longitude", 0.0);
            this->declare_parameter<double>("navigation.waypoints_custom.waypoint_" + std::to_string(i) + ".altitude", 0.0);
        }

        // RC Override Parameter Declaration
        this->declare_parameter<int>("navigation.rc.throttle", 1650);
        this->declare_parameter<int>("navigation.rc.min_value", 1100);
        this->declare_parameter<int>("navigation.rc.mid_value", 1500);
        this->declare_parameter<int>("navigation.rc.max_value", 1900);
        this->declare_parameter<int>("navigation.rc.steering_bias", 0);

        // Yaw PID Parameter Declaration (input normalized to [-1, 1] from [-180°, 180°])
        this->declare_parameter<double>("navigation.pid.yaw.kp", 2.0);
        this->declare_parameter<double>("navigation.pid.yaw.ki", 0.0);
        this->declare_parameter<double>("navigation.pid.yaw.kd", 0.2);
        this->declare_parameter<double>("navigation.pid.yaw.min_output", -1.0);
        this->declare_parameter<double>("navigation.pid.yaw.max_output", 1.0);

        // Parameter Setup
        load_parameter();

        RCLCPP_INFO(this->get_logger(), "GPS-NAV → Loaded %zu waypoint(s) | RC Throttle:%d", this->waypoints.size(), this->rc_throttle);
        for (size_t i = 0; i < this->waypoints.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "  WP_%zu: %.6f, %.6f, %.2f", i,
                        this->waypoints[i].latitude, this->waypoints[i].longitude, this->waypoints[i].altitude);
        }

        // Subscriber Initialization
        this->global_pos_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>("/mavros/global_position/global", rclcpp::SensorDataQoS(), std::bind(&GPSNavigation::global_pos_callback, this, std::placeholders::_1));
        this->compass_hdg_sub = this->create_subscription<std_msgs::msg::Float64>("/mavros/global_position/compass_hdg", rclcpp::SensorDataQoS(), std::bind(&GPSNavigation::compass_hdg_callback, this, std::placeholders::_1));
        this->mode_sub = this->create_subscription<std_msgs::msg::Bool>("/robot/mode", rclcpp::ServicesQoS(), std::bind(&GPSNavigation::mode_callback, this, std::placeholders::_1));
        this->gps_control_sub = this->create_subscription<std_msgs::msg::Bool>("/robot/control/gps", rclcpp::ServicesQoS(), std::bind(&GPSNavigation::gps_control_callback, this, std::placeholders::_1));
        this->compass_control_sub = this->create_subscription<std_msgs::msg::Bool>("/robot/control/compass", rclcpp::ServicesQoS(), std::bind(&GPSNavigation::compass_control_callback, this, std::placeholders::_1));
        this->vision_control_sub = this->create_subscription<std_msgs::msg::Bool>("/robot/control/vision", rclcpp::ServicesQoS(), std::bind(&GPSNavigation::vision_control_callback, this, std::placeholders::_1));
        this->reset_mission_sub = this->create_subscription<std_msgs::msg::Bool>("/mission/reset", rclcpp::ServicesQoS(), std::bind(&GPSNavigation::reset_mission_callback, this, std::placeholders::_1));

        // Publisher Initialization
        this->rc_override_pub = this->create_publisher<mavros_msgs::msg::OverrideRCIn>("/mavros/rc/override", rclcpp::ServicesQoS());
        this->curr_wp_pub = this->create_publisher<std_msgs::msg::Int32>("/robot/position/waypoint", rclcpp::ServicesQoS());
        this->total_wp_pub = this->create_publisher<std_msgs::msg::Int32>("/robot/position/waypoint_total", rclcpp::ServicesQoS());

        // Rate Timer Initialization
        this->loop_timer = this->create_wall_timer(20ms, std::bind(&GPSNavigation::runner, this));
        this->param_timer = this->create_wall_timer(1s, std::bind(&GPSNavigation::param_callback, this));

        RCLCPP_INFO(this->get_logger(), "GPS-NAV → node started (RC Override mode)");
    }

private:
    std::vector<WayPoint> load_waypoints() {
        std::vector<WayPoint> loaded;
        std::string prefix = "navigation.waypoints_custom";

        try {
            int count = 0;
            this->get_parameter_or(prefix + ".count", count, 0);

            for (int i = 0; i < count; ++i) {
                std::string wp_prefix = prefix + ".waypoint_" + std::to_string(i);
                WayPoint wp;
                this->get_parameter_or(wp_prefix + ".latitude", wp.latitude, 0.0);
                this->get_parameter_or(wp_prefix + ".longitude", wp.longitude, 0.0);
                this->get_parameter_or(wp_prefix + ".altitude", wp.altitude, 0.0);
                loaded.push_back(wp);
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "GPS-NAV → Failed to load waypoints: %s", e.what());
        }

        return loaded;
    }

    void load_parameter() {
        this->get_parameter_or("navigation.radius", this->radius, 2.0);
        this->waypoints = load_waypoints();

        this->get_parameter_or("navigation.rc.throttle", this->rc_throttle, 1650);
        this->get_parameter_or("navigation.rc.min_value", this->rc_min_value, 1100);
        this->get_parameter_or("navigation.rc.mid_value", this->rc_mid_value, 1500);
        this->get_parameter_or("navigation.rc.max_value", this->rc_max_value, 1900);
        this->get_parameter_or("navigation.rc.steering_bias", this->steering_bias, 0);

        double yaw_kp = 2.0;
        double yaw_ki = 0.0;
        double yaw_kd = 0.2;
        double yaw_min = -1.0;
        double yaw_max = 1.0;
        this->get_parameter_or("navigation.pid.yaw.kp", yaw_kp, 2.0);
        this->get_parameter_or("navigation.pid.yaw.ki", yaw_ki, 0.0);
        this->get_parameter_or("navigation.pid.yaw.kd", yaw_kd, 0.2);
        this->get_parameter_or("navigation.pid.yaw.min_output", yaw_min, -1.0);
        this->get_parameter_or("navigation.pid.yaw.max_output", yaw_max, 1.0);

        if (!this->yaw_pid || !this->yaw_pid->matches(yaw_kp, yaw_ki, yaw_kd, yaw_min, yaw_max)) {
            this->yaw_pid = std::make_unique<PID>(this->get_clock(), yaw_kp, yaw_ki, yaw_kd, yaw_min, yaw_max);
        }
    }

    void param_callback() {
        std::lock_guard<std::mutex> lock(this->mutex);
        const size_t before = this->waypoints.size();
        const int prev_throttle = this->rc_throttle;
        load_parameter();
        if (this->waypoints.size() != before) {
            RCLCPP_INFO(this->get_logger(), "GPS-NAV → Waypoints updated: %zu → %zu", before, this->waypoints.size());
            for (size_t i = 0; i < this->waypoints.size(); ++i) {
                RCLCPP_INFO(this->get_logger(), "  WP_%zu: %.6f, %.6f, %.2f", i,
                            this->waypoints[i].latitude, this->waypoints[i].longitude, this->waypoints[i].altitude);
            }
        }
        if (this->rc_throttle != prev_throttle) {
            RCLCPP_INFO(this->get_logger(), "GPS-NAV → RC Throttle updated: %d → %d", prev_throttle, this->rc_throttle);
        }
    }

    void global_pos_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->current_position = *msg;
        this->has_position = (msg->latitude != 0.0 || msg->longitude != 0.0);
    }

    void compass_hdg_callback(const std_msgs::msg::Float64::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->current_heading = fmod(msg->data, 360.0);
        if (this->current_heading < 0.0) {
            this->current_heading += 360.0;
        }
        this->has_heading = true;
    }

    void mode_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->auto_mode = msg->data;
    }

    void gps_control_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->gps_control = msg->data;
    }

    void compass_control_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->compass_control = msg->data;
    }

    void vision_control_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->vision_control = msg->data;
    }

    void reset_mission_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->current_waypoint = 0;
            this->is_finish = false;
            this->was_gps_active = false;
            if (this->yaw_pid) {
                this->yaw_pid->reset();
            }
            RCLCPP_INFO(this->get_logger(), "GPS-NAV → Successfully Reset Mission!");
        }
    }

    double calculate_distance(double lat1, double lon1, double lat2, double lon2) const {
        const double R = 6371000.0;
        const double phi1 = lat1 * M_PI / 180.0;
        const double phi2 = lat2 * M_PI / 180.0;
        const double delta_phi = (lat2 - lat1) * M_PI / 180.0;
        const double delta_lambda = (lon2 - lon1) * M_PI / 180.0;

        const double a = pow(sin(delta_phi / 2.0), 2) + cos(phi1) * cos(phi2) * pow(sin(delta_lambda / 2.0), 2);
        const double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
        return R * c;
    }

    double calculate_bearing_deg(double lat1, double lon1, double lat2, double lon2) const {
        const double phi1 = lat1 * M_PI / 180.0;
        const double phi2 = lat2 * M_PI / 180.0;
        const double delta_lambda = (lon2 - lon1) * M_PI / 180.0;

        const double y = sin(delta_lambda) * cos(phi2);
        const double x = cos(phi1) * sin(phi2) - sin(phi1) * cos(phi2) * cos(delta_lambda);
        double bearing_deg = atan2(y, x) * 180.0 / M_PI;
        bearing_deg = fmod(bearing_deg, 360.0);
        if (bearing_deg < 0.0) {
            bearing_deg += 360.0;
        }
        return bearing_deg;
    }

    double get_heading_error_deg(double target_heading_deg) const {
        double error = target_heading_deg - this->current_heading;
        if (error > 180.0) {
            error -= 360.0;
        } else if (error < -180.0) {
            error += 360.0;
        }
        return error;
    }

    int calculate_yaw_rc(double pid_output) const {
        int rc_value;
        if (pid_output >= 0.0) {
            rc_value = this->rc_mid_value + static_cast<int>(pid_output * (this->rc_max_value - this->rc_mid_value));
        } else {
            rc_value = this->rc_mid_value + static_cast<int>(pid_output * (this->rc_mid_value - this->rc_min_value));
        }
        rc_value += this->steering_bias;
        return std::max(this->rc_min_value, std::min(this->rc_max_value, rc_value));
    }

    void override_control(int yaw, int pitch, int throttle, int lateral) {
        mavros_msgs::msg::OverrideRCIn rc_override;
        rc_override.channels.fill(mavros_msgs::msg::OverrideRCIn::CHAN_NOCHANGE);
        rc_override.channels[0] = static_cast<uint16_t>(yaw);
        rc_override.channels[1] = static_cast<uint16_t>(pitch);
        rc_override.channels[2] = static_cast<uint16_t>(throttle);
        rc_override.channels[3] = static_cast<uint16_t>(lateral);
        this->rc_override_pub->publish(rc_override);
    }

    void gps_navigation(double lat, double lon) {
        const double target_bearing = calculate_bearing_deg(
            this->current_position.latitude, this->current_position.longitude, lat, lon);
        const double heading_error_deg = get_heading_error_deg(target_bearing);
        const double normalized_error = heading_error_deg / 180.0;

        const double pid_output = this->yaw_pid->compute(normalized_error);
        const int rc_yaw = calculate_yaw_rc(pid_output);

        this->override_control(rc_yaw, this->rc_mid_value, this->rc_throttle, this->rc_mid_value);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "GPS-NAV → Target:%.1f° Cur:%.1f° Err:%.1f° | RC Y:%d T:%d",
                             target_bearing, this->current_heading, heading_error_deg, rc_yaw, this->rc_throttle);
    }

    void runner() {
        std::lock_guard<std::mutex> lock(this->mutex);

        const int total = static_cast<int>(this->waypoints.size());
        if (total != this->last_total || ++this->total_pub_ticks >= 50) {
            auto total_msg = std_msgs::msg::Int32();
            total_msg.data = total;
            this->total_wp_pub->publish(total_msg);
            this->last_total = total;
            this->total_pub_ticks = 0;
        }

        if (this->current_waypoint >= total && total > 0 && !this->is_finish) {
            this->current_waypoint = total - 1;
        }

        const bool gps_active_now = this->auto_mode && this->gps_control && !this->compass_control && !this->vision_control;

        if (!this->is_finish && !this->waypoints.empty()) {
            const auto& current_wp = this->waypoints[this->current_waypoint];
            const double distance = calculate_distance(
                this->current_position.latitude, this->current_position.longitude,
                current_wp.latitude, current_wp.longitude);

            if (gps_active_now) {
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "WP_%d: Dist %.2fm | GPS:%d Compass:%d Vision:%d",
                                     this->current_waypoint, distance, this->gps_control, this->compass_control, this->vision_control);

                if (!this->has_position || !this->has_heading) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "GPS-NAV → Waiting for GPS (%d) and Compass (%d), holding neutral...",
                                         this->has_position, this->has_heading);
                    this->override_control(this->rc_mid_value, this->rc_mid_value, this->rc_mid_value, this->rc_mid_value);
                    return;
                }

                if (!this->was_gps_active && this->yaw_pid) {
                    this->yaw_pid->reset();
                }
                this->was_gps_active = true;

                gps_navigation(current_wp.latitude, current_wp.longitude);

                if (distance < this->radius) {
                    if (this->current_waypoint < static_cast<int>(this->waypoints.size()) - 1) {
                        this->current_waypoint++;
                        auto wp_msg = std_msgs::msg::Int32();
                        wp_msg.data = this->current_waypoint;
                        this->curr_wp_pub->publish(wp_msg);
                        if (this->yaw_pid) {
                            this->yaw_pid->reset();
                        }

                        RCLCPP_INFO(get_logger(), "GPS-NAV → Reached Waypoint %d", this->current_waypoint);
                        RCLCPP_INFO(get_logger(), "GPS-NAV → Moving to Waypoint %d", this->current_waypoint + 1);
                    } else {
                        this->is_finish = true;
                        this->was_gps_active = false;
                        auto wp_msg = std_msgs::msg::Int32();
                        wp_msg.data = this->current_waypoint + 1;
                        this->curr_wp_pub->publish(wp_msg);
                        this->override_control(this->rc_mid_value, this->rc_mid_value, this->rc_mid_value, this->rc_mid_value);
                        RCLCPP_INFO(this->get_logger(), "GPS-NAV → Reached last waypoint: Moving to Dock");
                    }
                }
            } else if (this->was_gps_active) {
                this->was_gps_active = false;
                if (this->yaw_pid) {
                    this->yaw_pid->reset();
                }
            }
        } else {
            if (this->was_gps_active) {
                this->was_gps_active = false;
                this->override_control(this->rc_mid_value, this->rc_mid_value, this->rc_mid_value, this->rc_mid_value);
                if (this->yaw_pid) {
                    this->yaw_pid->reset();
                }
            }
            if (this->is_finish) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "GPS-NAV →  Road to Finish!");
            }
        }
    }

    // Subscriber Declaration
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr global_pos_sub;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr compass_hdg_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gps_control_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr compass_control_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr vision_control_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_mission_sub;

    // Publisher Declaration
    rclcpp::Publisher<mavros_msgs::msg::OverrideRCIn>::SharedPtr rc_override_pub;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr curr_wp_pub;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr total_wp_pub;

    // Rate Timer Declaration
    rclcpp::TimerBase::SharedPtr loop_timer;
    rclcpp::TimerBase::SharedPtr param_timer;

    // Mutex Declaration
    std::mutex mutex;

    // PID Controller
    std::unique_ptr<PID> yaw_pid;

    // Variable Declaration
    sensor_msgs::msg::NavSatFix current_position;
    std::vector<WayPoint> waypoints;

    // RC Override Parameters
    int rc_throttle = 1650;
    int rc_min_value = 1100;
    int rc_mid_value = 1500;
    int rc_max_value = 1900;
    int steering_bias = 0;

    // Variable Initialization
    double radius = 2.0;
    double current_heading = 0.0;
    int current_waypoint = 0;
    int last_total = -1;
    int total_pub_ticks = 0;
    bool has_position = false;
    bool has_heading = false;
    bool auto_mode = false;
    bool gps_control = false;
    bool compass_control = false;
    bool vision_control = false;
    bool was_gps_active = false;
    bool is_finish = false;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GPSNavigation>();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
