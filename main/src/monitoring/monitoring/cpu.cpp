#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <exception>
#include <fstream>
#include <sstream>
#include <string>

using namespace std::chrono_literals;

class CPUNode : public rclcpp::Node {
public:
    CPUNode()
        : Node("cpu_node")
        , prev_idle(0)
        , prev_total(0) {

        // Publisher Initialization
        this->cpu_pub = this->create_publisher<std_msgs::msg::Float32>("/robot/cpu", rclcpp::ServicesQoS());
        this->gpu_pub = this->create_publisher<std_msgs::msg::Float32>("/robot/gpu", rclcpp::ServicesQoS());

        // Rate Timer Initialization
        this->loop_timer = this->create_wall_timer(1s, std::bind(&CPUNode::data_publisher, this));

        RCLCPP_INFO(this->get_logger(), "MONITORING → CPU/GPU node started");
    }

private:
    static float clamp_percent(float value) {
        return std::max(0.0f, std::min(100.0f, value));
    }

    float get_cpu_usage() {
        std::ifstream stat_file("/proc/stat");
        if (!stat_file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open /proc/stat");
            return 0.0f;
        }

        std::string line;
        std::getline(stat_file, line);
        stat_file.close();

        std::istringstream iss(line);
        std::string cpu_label;
        iss >> cpu_label;
        if (cpu_label != "cpu") {
            RCLCPP_ERROR(this->get_logger(), "Unexpected format in /proc/stat");
            return 0.0f;
        }

        unsigned long long user, nice, system, idle, iowait, irq, softirq, steal;
        iss >> user >> nice >> system >> idle >> iowait >> irq >> softirq >> steal;

        unsigned long long total = user + nice + system + idle + iowait + irq + softirq + steal;
        unsigned long long idle_total = idle + iowait;

        if (this->prev_total == 0) {
            this->prev_total = total;
            this->prev_idle = idle_total;
            return 0.0f;
        }

        unsigned long long delta_total = total - this->prev_total;
        unsigned long long delta_idle = idle_total - this->prev_idle;

        float usage = 0.0f;
        if (delta_total > 0) {
            usage = (static_cast<float>(delta_total - delta_idle) / delta_total) * 100.0f;
        }

        this->prev_total = total;
        this->prev_idle = idle_total;

        return usage;
    }

    float get_gpu_usage_from_tegrastats() {
        FILE* pipe = popen("tegrastats --interval 1000 --count 1 2>/dev/null", "r");
        if (!pipe) {
            return -1.0f;
        }

        float usage = -1.0f;
        char buffer[2048];
        while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
            std::string line(buffer);
            const auto label = line.find("GR3D_FREQ");
            if (label == std::string::npos) {
                continue;
            }

            const auto space = line.find(' ', label);
            const auto percent = line.find('%', label);
            if (space == std::string::npos || percent == std::string::npos || percent <= space) {
                continue;
            }

            try {
                usage = std::stof(line.substr(space + 1, percent - space - 1));
            } catch (const std::exception&) {
                usage = -1.0f;
            }
        }

        pclose(pipe);
        return usage;
    }

    float get_gpu_usage() {
        // Jetson exposes GPU load as a 0-1000 (or 0-100) sysfs value depending on JetPack.
        const char* load_paths[] = {
            "/sys/devices/platform/gpu.0/load",
            "/sys/devices/gpu.0/load",
            "/sys/devices/platform/17000000.gpu/load",
            "/sys/devices/platform/17000000.ga10b/load",
        };

        for (const char* path : load_paths) {
            std::ifstream load_file(path);
            if (!load_file.is_open()) {
                continue;
            }

            int raw_load = -1;
            load_file >> raw_load;
            if (load_file.fail() || raw_load < 0) {
                continue;
            }

            float percent = (raw_load > 100) ? (static_cast<float>(raw_load) / 10.0f)
                                             : static_cast<float>(raw_load);
            return clamp_percent(percent);
        }

        const float tegrastats_usage = get_gpu_usage_from_tegrastats();
        if (tegrastats_usage >= 0.0f) {
            return clamp_percent(tegrastats_usage);
        }

        return 0.0f;
    }

    void data_publisher() {
        float cpu_usage = get_cpu_usage();
        float gpu_usage = get_gpu_usage();

        auto cpu_message = std_msgs::msg::Float32();
        cpu_message.data = cpu_usage;
        this->cpu_pub->publish(cpu_message);

        auto gpu_message = std_msgs::msg::Float32();
        gpu_message.data = gpu_usage;
        this->gpu_pub->publish(gpu_message);

        if (cpu_usage > 80.0f || gpu_usage > 80.0f) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "MONITORING → High load | CPU: %.2f %% | GPU: %.2f %%", cpu_usage, gpu_usage);
        } else {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "MONITORING → CPU: %.2f %% | GPU: %.2f %%", cpu_usage, gpu_usage);
        }
    }

    // Publisher Declaration
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cpu_pub;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr gpu_pub;

    // Rate Timer Declaration
    rclcpp::TimerBase::SharedPtr loop_timer;

    // Variable Declaration
    unsigned long long prev_idle;
    unsigned long long prev_total;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CPUNode>();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
