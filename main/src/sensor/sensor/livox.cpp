#define _USE_MATH_DEFINES
#include <arpa/inet.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

using namespace std::chrono_literals;

namespace {

struct PointXYZI {
    float x;
    float y;
    float z;
    float intensity;
};

constexpr size_t kMaxBufferedPoints = 200000;
constexpr const char* kDefaultGeneratedCfgPath = "/tmp/livox_mid360_runtime.json";

std::string ip_handle_to_string(uint32_t handle) {
    struct in_addr addr;
    addr.s_addr = handle;
    return std::string(inet_ntoa(addr));
}

}  // namespace

class LivoxNode : public rclcpp::Node {
public:
    LivoxNode()
        : Node("livox_node") {
        // Driver parameters
        this->declare_parameter<std::string>("livox.host_ip", "192.168.1.50");
        this->declare_parameter<std::string>("livox.lidar_ip", "");
        this->declare_parameter<std::string>("livox.config_path", "");
        this->declare_parameter<std::string>("livox.frame_id", "livox_frame");
        this->declare_parameter<double>("livox.publish_freq", 10.0);
        this->declare_parameter<int>("livox.pcl_data_type", 1);
        this->declare_parameter<int>("livox.pattern_mode", 0);

        // Obstacle filter parameters
        this->declare_parameter<double>("livox.min_range", 0.5);
        this->declare_parameter<double>("livox.max_range", 5.0);
        this->declare_parameter<int>("livox.min_point", 10);
        this->declare_parameter<double>("livox.min_angle", 345.0);
        this->declare_parameter<double>("livox.max_angle", 15.0);
        this->declare_parameter<double>("livox.min_height", -0.5);
        this->declare_parameter<double>("livox.max_height", 0.5);

        this->host_ip_       = this->get_parameter("livox.host_ip").as_string();
        this->lidar_ip_      = this->get_parameter("livox.lidar_ip").as_string();
        this->config_path_   = this->get_parameter("livox.config_path").as_string();
        this->frame_id_      = this->get_parameter("livox.frame_id").as_string();
        this->publish_freq_  = std::max(0.5, std::min(100.0, this->get_parameter("livox.publish_freq").as_double()));
        this->pcl_data_type_ = static_cast<int>(this->get_parameter("livox.pcl_data_type").as_int());
        this->pattern_mode_  = static_cast<int>(this->get_parameter("livox.pattern_mode").as_int());
        load_filter_parameters();

        this->last_cloud_time_ = this->get_clock()->now();

        this->cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar", 10);
        this->lidar_pub_ = this->create_publisher<std_msgs::msg::Bool>("/robot/lidar", 1);

        init_cloud_template();
        if (!init_livox_sdk()) {
            RCLCPP_ERROR(this->get_logger(), "LIVOX → Failed to initialize Livox-SDK2");
        }

        const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(1.0 / this->publish_freq_));
        this->pub_timer_ = this->create_wall_timer(
            period, std::bind(&LivoxNode::publish_timer_callback, this));
        this->param_timer_ = this->create_wall_timer(
            1s, std::bind(&LivoxNode::param_callback, this));

        RCLCPP_INFO(this->get_logger(),
            "LIVOX → All-in-one node started | host_ip=%s lidar_ip=%s freq=%.1fHz",
            this->host_ip_.c_str(),
            this->lidar_ip_.empty() ? "auto" : this->lidar_ip_.c_str(),
            this->publish_freq_);
    }

    ~LivoxNode() override {
        this->shutting_down_.store(true);
        if (this->sdk_initialized_) {
            LivoxLidarSdkUninit();
            this->sdk_initialized_ = false;
        }
    }

private:
    void load_filter_parameters() {
        std::lock_guard<std::mutex> lock(this->param_mutex_);
        this->min_range_  = this->get_parameter("livox.min_range").as_double();
        this->max_range_  = this->get_parameter("livox.max_range").as_double();
        this->min_point_  = static_cast<int>(this->get_parameter("livox.min_point").as_int());
        this->min_angle_  = this->get_parameter("livox.min_angle").as_double();
        this->max_angle_  = this->get_parameter("livox.max_angle").as_double();
        this->min_height_ = this->get_parameter("livox.min_height").as_double();
        this->max_height_ = this->get_parameter("livox.max_height").as_double();
    }

    void param_callback() {
        load_filter_parameters();
    }

    void init_cloud_template() {
        this->cloud_template_.header.frame_id = this->frame_id_;
        this->cloud_template_.height = 1;
        this->cloud_template_.is_bigendian = false;
        this->cloud_template_.is_dense = true;
        this->cloud_template_.point_step = sizeof(PointXYZI);

        const char* names[4] = {"x", "y", "z", "intensity"};
        this->cloud_template_.fields.resize(4);
        for (uint32_t i = 0; i < 4; ++i) {
            this->cloud_template_.fields[i].name = names[i];
            this->cloud_template_.fields[i].offset = i * sizeof(float);
            this->cloud_template_.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
            this->cloud_template_.fields[i].count = 1;
        }
    }

    bool write_runtime_config(const std::string& path) const {
        std::ofstream out(path, std::ios::trunc);
        if (!out.is_open()) {
            return false;
        }

        out << "{\n"
            << "  \"MID360\": {\n"
            << "    \"lidar_net_info\": {\n"
            << "      \"cmd_data_port\": 56100,\n"
            << "      \"push_msg_port\": 56200,\n"
            << "      \"point_data_port\": 56300,\n"
            << "      \"imu_data_port\": 56400,\n"
            << "      \"log_data_port\": 56500\n"
            << "    },\n"
            << "    \"host_net_info\": [\n"
            << "      {\n"
            << "        \"host_ip\": \"" << this->host_ip_ << "\",\n"
            << "        \"cmd_data_port\": 56101,\n"
            << "        \"push_msg_port\": 56201,\n"
            << "        \"point_data_port\": 56301,\n"
            << "        \"imu_data_port\": 56401,\n"
            << "        \"log_data_port\": 56501";

        if (!this->lidar_ip_.empty() && this->lidar_ip_ != "auto") {
            out << ",\n        \"lidar_ip\": [\"" << this->lidar_ip_ << "\"]";
        }

        out << "\n      }\n"
            << "    ]\n"
            << "  }\n"
            << "}\n";
        return out.good();
    }

    bool init_livox_sdk() {
        // Avoid spdlog symbol/logger conflicts with ROS 2 rcl_logging_spdlog
        DisableLivoxSdkConsoleLogger();

        std::string active_cfg = this->config_path_;
        if (active_cfg.empty()) {
            active_cfg = kDefaultGeneratedCfgPath;
            if (!write_runtime_config(active_cfg)) {
                RCLCPP_ERROR(this->get_logger(), "LIVOX → Failed to write runtime config: %s", active_cfg.c_str());
                return false;
            }
        }

        RCLCPP_INFO(this->get_logger(), "LIVOX → Using SDK2 config: %s", active_cfg.c_str());

        if (!LivoxLidarSdkInit(active_cfg.c_str())) {
            LivoxLidarSdkUninit();
            return false;
        }

        SetLivoxLidarPointCloudCallBack(&LivoxNode::sdk_point_cloud_cb, this);
        SetLivoxLidarInfoChangeCallback(&LivoxNode::sdk_info_change_cb, this);
        this->sdk_initialized_ = true;
        return true;
    }

    static void sdk_work_mode_cb(livox_status status, uint32_t handle,
                                 LivoxLidarAsyncControlResponse* response, void* client_data) {
        auto* self = static_cast<LivoxNode*>(client_data);
        if (!self || self->shutting_down_.load()) {
            return;
        }
        if (status != kLivoxLidarStatusSuccess || !response || response->ret_code != 0) {
            RCLCPP_WARN_THROTTLE(self->get_logger(), *self->get_clock(), 2000,
                "LIVOX → Retrying Normal work mode for %s (status=%d)",
                ip_handle_to_string(handle).c_str(), static_cast<int>(status));
            SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, &LivoxNode::sdk_work_mode_cb, self);
            return;
        }
        RCLCPP_INFO(self->get_logger(), "LIVOX → LiDAR %s entered Normal sampling mode",
            ip_handle_to_string(handle).c_str());
    }

    static void sdk_info_change_cb(uint32_t handle, const LivoxLidarInfo* info, void* client_data) {
        auto* self = static_cast<LivoxNode*>(client_data);
        if (!self || self->shutting_down_.load() || !info) {
            return;
        }

        RCLCPP_INFO(self->get_logger(), "LIVOX → Connected to MID-360 | IP:%s SN:%s",
            ip_handle_to_string(handle).c_str(), info->sn);

        if (self->pcl_data_type_ >= 1 && self->pcl_data_type_ <= 3) {
            SetLivoxLidarPclDataType(
                handle, static_cast<LivoxLidarPointDataType>(self->pcl_data_type_), nullptr, nullptr);
        }
        if (self->pattern_mode_ >= 0 && self->pattern_mode_ <= 2) {
            SetLivoxLidarScanPattern(
                handle, static_cast<LivoxLidarScanPattern>(self->pattern_mode_), nullptr, nullptr);
        }
        SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, &LivoxNode::sdk_work_mode_cb, self);
    }

    static void sdk_point_cloud_cb(uint32_t /*handle*/, uint8_t /*dev_type*/,
                                   LivoxLidarEthernetPacket* data, void* client_data) {
        auto* self = static_cast<LivoxNode*>(client_data);
        if (!self || self->shutting_down_.load() || !data || data->dot_num == 0) {
            return;
        }

        std::vector<PointXYZI> batch;
        batch.reserve(data->dot_num);

        if (data->data_type == kLivoxLidarCartesianCoordinateHighData) {
            const auto* pts = reinterpret_cast<const LivoxLidarCartesianHighRawPoint*>(data->data);
            for (uint16_t i = 0; i < data->dot_num; ++i) {
                batch.push_back({
                    static_cast<float>(pts[i].x) * 0.001f,
                    static_cast<float>(pts[i].y) * 0.001f,
                    static_cast<float>(pts[i].z) * 0.001f,
                    static_cast<float>(pts[i].reflectivity)
                });
            }
        } else if (data->data_type == kLivoxLidarCartesianCoordinateLowData) {
            const auto* pts = reinterpret_cast<const LivoxLidarCartesianLowRawPoint*>(data->data);
            for (uint16_t i = 0; i < data->dot_num; ++i) {
                batch.push_back({
                    static_cast<float>(pts[i].x) * 0.01f,
                    static_cast<float>(pts[i].y) * 0.01f,
                    static_cast<float>(pts[i].z) * 0.01f,
                    static_cast<float>(pts[i].reflectivity)
                });
            }
        } else if (data->data_type == kLivoxLidarSphericalCoordinateData) {
            const auto* pts = reinterpret_cast<const LivoxLidarSpherPoint*>(data->data);
            for (uint16_t i = 0; i < data->dot_num; ++i) {
                const float r = static_cast<float>(pts[i].depth) * 0.001f;
                const float theta = static_cast<float>(pts[i].theta) * 0.01f * static_cast<float>(M_PI) / 180.0f;
                const float phi = static_cast<float>(pts[i].phi) * 0.01f * static_cast<float>(M_PI) / 180.0f;
                const float sin_theta = std::sin(theta);
                batch.push_back({
                    r * sin_theta * std::cos(phi),
                    r * sin_theta * std::sin(phi),
                    r * std::cos(theta),
                    static_cast<float>(pts[i].reflectivity)
                });
            }
        } else if (data->data_type == kLivoxLidarDoubleEchoData) {
            const auto* pts = reinterpret_cast<const LivoxLidarDoubleEchoRawPoint*>(data->data);
            for (uint16_t i = 0; i < data->dot_num; ++i) {
                batch.push_back({
                    static_cast<float>(pts[i].x1) * 0.001f,
                    static_cast<float>(pts[i].y1) * 0.001f,
                    static_cast<float>(pts[i].z1) * 0.001f,
                    static_cast<float>(pts[i].reflectivity1)
                });
            }
        }

        if (batch.empty()) {
            return;
        }

        std::lock_guard<std::mutex> lock(self->points_mutex_);
        if (self->pending_points_.size() + batch.size() <= kMaxBufferedPoints) {
            self->pending_points_.insert(self->pending_points_.end(), batch.begin(), batch.end());
        }
    }

    static bool angle_in_range(double angle_deg, double min_ang, double max_ang) {
        return (min_ang > max_ang)
            ? (angle_deg >= min_ang || angle_deg <= max_ang)
            : (angle_deg >= min_ang && angle_deg <= max_ang);
    }

    void publish_timer_callback() {
        std::vector<PointXYZI> frame_points;
        {
            std::lock_guard<std::mutex> lock(this->points_mutex_);
            frame_points.swap(this->pending_points_);
        }

        const rclcpp::Time now = this->get_clock()->now();
        if (frame_points.empty()) {
            const double since_last = (now - this->last_cloud_time_).seconds();
            if (since_last > 3.0) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "LIVOX → Waiting for MID-360 packets (host_ip=%s, lidar_ip=%s). Check cable, power, and ping.",
                    this->host_ip_.c_str(),
                    this->lidar_ip_.empty() ? "auto" : this->lidar_ip_.c_str());
            }
            return;
        }

        this->last_cloud_time_ = now;

        // Publish /livox/lidar (PointCloud2)
        sensor_msgs::msg::PointCloud2 cloud_msg = this->cloud_template_;
        cloud_msg.header.stamp = now;
        cloud_msg.width = static_cast<uint32_t>(frame_points.size());
        cloud_msg.row_step = cloud_msg.width * cloud_msg.point_step;
        cloud_msg.data.resize(frame_points.size() * sizeof(PointXYZI));
        std::memcpy(cloud_msg.data.data(), frame_points.data(), cloud_msg.data.size());
        this->cloud_pub_->publish(cloud_msg);

        // Snapshot filter parameters
        double min_r, max_r, min_ang, max_ang, min_h, max_h;
        int min_pts;
        {
            std::lock_guard<std::mutex> lock(this->param_mutex_);
            min_r = this->min_range_;
            max_r = this->max_range_;
            min_pts = this->min_point_;
            min_ang = this->min_angle_;
            max_ang = this->max_angle_;
            min_h = this->min_height_;
            max_h = this->max_height_;
        }

        int valid_count = 0;
        double last_angle = 0.0;
        for (const auto& pt : frame_points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                continue;
            }
            if (pt.z < min_h || pt.z > max_h) {
                continue;
            }
            const double range = std::sqrt(static_cast<double>(pt.x) * pt.x +
                                           static_cast<double>(pt.y) * pt.y);
            if (range <= min_r || range > max_r) {
                continue;
            }
            double angle_deg = std::atan2(static_cast<double>(pt.y), static_cast<double>(pt.x)) * 180.0 / M_PI;
            if (angle_deg < 0.0) {
                angle_deg += 360.0;
            }
            if (!angle_in_range(angle_deg, min_ang, max_ang)) {
                continue;
            }
            valid_count++;
            last_angle = angle_deg;
        }

        std_msgs::msg::Bool detection_msg;
        detection_msg.data = valid_count >= min_pts;
        this->lidar_pub_->publish(detection_msg);

        if (detection_msg.data) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "LIVOX → Object detected | Points:%d Angle:%.1f Range:%.2f-%.2fm Height:%.2f-%.2fm",
                valid_count, last_angle, min_r, max_r, min_h, max_h);
        } else {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "LIVOX → Streaming %zu pts | Filtered:%d/%d | Clear",
                frame_points.size(), valid_count, min_pts);
        }
    }

    // ROS interfaces
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lidar_pub_;
    rclcpp::TimerBase::SharedPtr pub_timer_;
    rclcpp::TimerBase::SharedPtr param_timer_;
    sensor_msgs::msg::PointCloud2 cloud_template_;

    // SDK & thread state
    std::atomic<bool> shutting_down_{false};
    bool sdk_initialized_ = false;
    std::mutex points_mutex_;
    std::vector<PointXYZI> pending_points_;
    rclcpp::Time last_cloud_time_;

    // Configuration & filter parameters
    std::string host_ip_;
    std::string lidar_ip_;
    std::string config_path_;
    std::string frame_id_;
    double publish_freq_;
    int pcl_data_type_;
    int pattern_mode_;

    std::mutex param_mutex_;
    double min_range_;
    double max_range_;
    int min_point_;
    double min_angle_;
    double max_angle_;
    double min_height_;
    double max_height_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LivoxNode>();

    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();

    return 0;
}
