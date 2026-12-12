#include <chrono>
#include <mavros_msgs/msg/state.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class PlannerNode : public rclcpp::Node {
public:
    PlannerNode()
        : Node("planner_node") {

        // Parameter Declaration
        this->declare_parameter<bool>("vision.correction_enabled", true);
        this->declare_parameter<bool>("vision.require_distance", true);
        this->declare_parameter<double>("vision.enter_distance_m", 1.0);
        this->declare_parameter<double>("vision.exit_distance_m", 1.5);

        // Parameter Setup
        this->load_parameter();

        // Subscriber Initialization
        this->state_sub = this->create_subscription<mavros_msgs::msg::State>("/mavros/state", rclcpp::SensorDataQoS(), std::bind(&PlannerNode::state_callback, this, std::placeholders::_1));
        this->mode_sub = this->create_subscription<std_msgs::msg::Bool>("/robot/mode", rclcpp::ServicesQoS(), std::bind(&PlannerNode::mode_callback, this, std::placeholders::_1));
        this->curr_wp_sub = this->create_subscription<std_msgs::msg::Int32>("/robot/position/waypoint", rclcpp::ServicesQoS(), std::bind(&PlannerNode::curr_wp_callback, this, std::placeholders::_1));
        this->total_wp_sub = this->create_subscription<std_msgs::msg::Int32>("/robot/position/waypoint_total", rclcpp::ServicesQoS(), std::bind(&PlannerNode::total_wp_callback, this, std::placeholders::_1));
        this->obj_detection_sub = this->create_subscription<std_msgs::msg::Bool>("/detect/object/bool", rclcpp::ServicesQoS(), std::bind(&PlannerNode::obj_detection_callback, this, std::placeholders::_1));
        this->depth_sub = this->create_subscription<std_msgs::msg::Float32>("/robot/vision/depth_distance", rclcpp::ServicesQoS(), std::bind(&PlannerNode::depth_callback, this, std::placeholders::_1));
        this->reset_mission_sub = this->create_subscription<std_msgs::msg::Bool>("/mission/reset", rclcpp::ServicesQoS(), std::bind(&PlannerNode::reset_mission_callback, this, std::placeholders::_1));

        // Publisher Initialization
        this->setmode_pub = this->create_publisher<std_msgs::msg::String>("/robot/setmode", rclcpp::ServicesQoS());
        this->gps_control_pub = this->create_publisher<std_msgs::msg::Bool>("/robot/control/gps", rclcpp::ServicesQoS());
        this->compass_control_pub = this->create_publisher<std_msgs::msg::Bool>("/robot/control/compass", rclcpp::ServicesQoS());
        this->vision_control_pub = this->create_publisher<std_msgs::msg::Bool>("/robot/control/vision", rclcpp::ServicesQoS());
        this->mission_pub = this->create_publisher<std_msgs::msg::String>("/robot/mission", rclcpp::ServicesQoS());

        // Rate Timer Initialization
        this->loop_timer = this->create_wall_timer(20ms, std::bind(&PlannerNode::runner, this));
        this->param_timer = this->create_wall_timer(1s, std::bind(&PlannerNode::param_callback, this));

        RCLCPP_INFO(this->get_logger(), "PLANNER → node started");
    }

private:
    void load_parameter() {
        this->correction_enabled = this->get_parameter("vision.correction_enabled").as_bool();
        this->require_distance = this->get_parameter("vision.require_distance").as_bool();
        this->enter_distance_m = this->get_parameter("vision.enter_distance_m").as_double();
        this->exit_distance_m = this->get_parameter("vision.exit_distance_m").as_double();
    }

    void param_callback() {
        this->load_parameter();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "PLANNER → Parameters Reloaded!");
    }

    void state_callback(const mavros_msgs::msg::State::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->current_state = *msg;
    }

    void mode_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->auto_mode = msg->data;
    }

    void curr_wp_callback(const std_msgs::msg::Int32::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->current_waypoint = msg->data;
    }

    void total_wp_callback(const std_msgs::msg::Int32::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->total_wp = msg->data;
    }

    void obj_detection_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->objects_detected = msg->data;
    }

    void depth_callback(const std_msgs::msg::Float32::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->object_distance = msg->data;
    }

    void reset_mission_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->current_waypoint = 0;
            this->finished = false;
            this->hold_set = false;
            this->vision_active = false;
            this->objects_detected = false;
            this->object_distance = -1.0;
            this->mission = "";
            RCLCPP_INFO(this->get_logger(), "PLANNER → Successfully Reset Mission!");
        }
    }

    void set_navigation_control(const std::string& mode, bool gps, bool compass, bool vision) {
        if (this->current_state.mode != mode) {
            auto mode_msg = std_msgs::msg::String();
            mode_msg.data = mode;
            this->setmode_pub->publish(mode_msg);
        }

        this->gps_control = gps;
        this->compass_control = compass;
        this->vision_control = vision;

        auto gps_msg = std_msgs::msg::Bool();
        gps_msg.data = gps;
        this->gps_control_pub->publish(gps_msg);

        auto compass_msg = std_msgs::msg::Bool();
        compass_msg.data = compass;
        this->compass_control_pub->publish(compass_msg);

        auto vision_msg = std_msgs::msg::Bool();
        vision_msg.data = vision;
        this->vision_control_pub->publish(vision_msg);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "PLANNER → Mode:%s | GPS:%d Compass:%d Vision:%d", mode.c_str(), gps, compass, vision);
    }

    void gps_navigation() {
        // MANUAL mode allows gps_nav to control throttle & steering directly via /mavros/rc/override.
        this->set_navigation_control("MANUAL", true, false, false);
    }

    void vision_navigation() {
        this->set_navigation_control("MANUAL", false, false, true);
    }

    void mission_planner() {
        std::lock_guard<std::mutex> lock(this->mutex);

        if (!this->auto_mode) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "PLANNER → RC AUTO mode is disabled, waiting for RC AUTO mode...");
            return;
        }

        // All waypoints reached → hold at the final point.
        if (this->total_wp > 0 && this->current_waypoint >= this->total_wp) {
            this->finished = true;
            return;
        }

        // Second correction: object detected within range → vision takes over.
        bool near = false;
        if (this->objects_detected) {
            if (!this->require_distance) {
                near = true;
            } else if (this->object_distance > 0.0) {
                near = this->vision_active
                           ? (this->object_distance < this->exit_distance_m)
                           : (this->object_distance <= this->enter_distance_m);
            }
        }

        if (this->correction_enabled && near) {
            this->vision_active = true;
            this->mission = "Vision Correction";
            this->vision_navigation();
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "PLANNER → Object at %.2fm: Vision correction active", this->object_distance);
        } else {
            this->vision_active = false;
            this->mission = "Path Following";
            this->gps_navigation();
        }
    }

    bool check_state() {
        std::lock_guard<std::mutex> lock(this->mutex);

        if (!this->current_state.connected) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "FCU is not connected, waiting for FCU connection...");
            return false;
        }

        if (!this->current_state.armed) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Robot is DISARMED, waiting for ARMING command...");
            return false;
        }

        if (this->current_state.mode != "GUIDED" && this->current_state.mode != "MANUAL" && this->current_state.mode != "HOLD") {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Robot is in %s mode, waiting for GUIDED, MANUAL or HOLD mode...", this->current_state.mode.c_str());
            return false;
        }

        return true;
    }

    void runner() {
        {
            std::lock_guard<std::mutex> lock(this->mutex);

            if (this->finished) {
                if (!this->hold_set) {
                    this->mission = "Mission Complete";
                    this->set_navigation_control("HOLD", false, false, false);
                    this->hold_set = true;
                    RCLCPP_INFO(this->get_logger(), "PLANNER → Mission complete, holding position");
                }

                auto mission_msg = std_msgs::msg::String();
                mission_msg.data = this->mission;
                this->mission_pub->publish(mission_msg);
                return;
            }
        }

        if (!this->check_state()) {
            return;
        }

        this->mission_planner();

        {
            std::lock_guard<std::mutex> lock(this->mutex);

            auto mission_msg = std_msgs::msg::String();
            mission_msg.data = this->mission;
            this->mission_pub->publish(mission_msg);

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "PLANNER → WP:%d/%d | Mission:%s | Dist:%.2f | Obj:%s", this->current_waypoint, this->total_wp, this->mission.c_str(), this->object_distance, this->objects_detected ? "YES" : "no");
        }
    }

    // Subscriber Declaration
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_sub;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr curr_wp_sub;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr total_wp_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obj_detection_sub;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr depth_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_mission_sub;

    // Publisher Declaration
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr setmode_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gps_control_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr compass_control_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr vision_control_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_pub;

    // Rate Timer Declaration
    rclcpp::TimerBase::SharedPtr loop_timer;
    rclcpp::TimerBase::SharedPtr param_timer;

    // Variable Declaration
    std::mutex mutex;
    mavros_msgs::msg::State current_state;
    std::string mission;

    // Variable Initialization
    bool auto_mode = false;
    bool gps_control = false;
    bool compass_control = false;
    bool vision_control = false;
    bool objects_detected = false;
    bool vision_active = false;
    bool finished = false;
    bool hold_set = false;
    bool correction_enabled = true;
    bool require_distance = true;
    double enter_distance_m = 1.0;
    double exit_distance_m = 1.5;
    double object_distance = -1.0;
    int current_waypoint = 0;
    int total_wp = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PlannerNode>();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
