#include "rclcpp/rclcpp.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <cstdlib>
#include <csignal>
#include <unistd.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <regex>
#include <array>
#include <memory>
#include <algorithm>
#include "ament_index_cpp/get_package_share_directory.hpp"

using namespace std::chrono_literals;

#define PID_FILE "/tmp/gstreamer.pid"

class GStreamerManager : public rclcpp::Node {
public:
    GStreamerManager() : Node("gstreamer_manager") {
        this->declare_parameter<std::string>("config_file", "config/stream_config.yaml");
        this->declare_parameter<std::string>("params_file", "config/precheck_params.yaml");
        this->declare_parameter<int>("startup_delay_ms", 100); // 可选延迟

        int delay_ms = this->get_parameter("startup_delay_ms").as_int();
        if (delay_ms > 0) {
            RCLCPP_INFO(this->get_logger(), "等待 %d ms 启动...", delay_ms);
            std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
        }

        command_ = load_command_from_config();


        rclcpp::on_shutdown([this]() {
            this->cleanup();
        });

        // 启动守护线程
        start_watchdog();

        RCLCPP_INFO(this->get_logger(), "GStreamer 流管理器已启动。");
    }

    ~GStreamerManager() {
        cleanup();
    }

private:
    pid_t gst_pid_ = -1;
    std::string command_;


// 工具函数：展开 ${VAR} 为环境变量值
// std::string expand_env_vars(const std::string& input) {
//     std::regex env_pattern(R"(\$\{([^}]+)\})");
//     std::smatch match;
//     std::string result = input;

//     while (std::regex_search(result, match, env_pattern)) {
//         std::string var_name = match[1].str();
//         const char* var_value = std::getenv(var_name.c_str());
//         std::string replacement = (var_value ? var_value : "");

//         // 替换 ${VAR} → 环境变量值
//         result.replace(match.position(0), match.length(0), replacement);
//     }

//     return result;
// }


std::string load_command_from_config() {
    YAML::Node config;

    // 获取配置文件路径
    std::string relative_path = this->get_parameter("config_file").as_string();
    std::string package_share_dir = ament_index_cpp::get_package_share_directory("gstreamer_manager");
    std::string config_path = package_share_dir + "/" + relative_path;

    RCLCPP_INFO(this->get_logger(), "Loading config: %s", config_path.c_str());

    // 加载YAML配置
    try {
        config = YAML::LoadFile(config_path);
    } catch (const YAML::Exception& e) {
        RCLCPP_FATAL(this->get_logger(), "配置文件加载失败: %s", e.what());
        throw;
    }

    std::string gstreamer_command = config["gstreamer_command"].as<std::string>();
    RCLCPP_INFO(this->get_logger(), "配置读取命令: %s", gstreamer_command.c_str());

    // 执行预检（如果启用）
    if (config["precheck"]["enable"].as<bool>()) {
        std::string precheck_script = package_share_dir + "/scripts/gstreamer_precheck.sh";

        // 安全执行脚本
        std::unique_ptr<FILE, decltype(&pclose)> pipe(
            popen((precheck_script + " 2>&1").c_str(), "r"),
            pclose
        );

        if (!pipe) {
            throw std::runtime_error("Failed to execute precheck script");
        }

        // // 读取输出并设置环境变量
        // std::array<char, 128> buffer;
        // while (fgets(buffer.data(), buffer.size(), pipe.get())) {
        //     std::string line(buffer.data());
        //     if (line.find("export ") == 0) {
        //         std::string env_var = line.substr(7); // 去掉"export "
        //         size_t equal_pos = env_var.find('=');
        //         if (equal_pos != std::string::npos) {
        //             std::string key = env_var.substr(0, equal_pos);
        //             std::string value = env_var.substr(equal_pos + 1);
        //             value.erase(std::remove(value.begin(), value.end(), '\n'), value.end());
        //             setenv(key.c_str(), value.c_str(), 1); // 更安全的 putenv 替代方案
        //         }
        //     }
        // }
    }

    // // 展开命令中的环境变量
    // gstreamer_command = expand_env_vars(gstreamer_command);

    RCLCPP_INFO(this->get_logger(), "最终执行命令(已展开): %s", gstreamer_command.c_str());
    return gstreamer_command;
}


    void start_watchdog() {
        std::thread([this]() {
            while (rclcpp::ok()) {
                if (gst_pid_ <= 0) {
                    // 第一次或之前失败后重新启动
                    RCLCPP_INFO(this->get_logger(), "尝试启动 GStreamer...");
                    start_gstreamer(command_);
                }
                // 等待子进程结束
                int status;
                pid_t result = waitpid(gst_pid_, &status, 0);

                if (result > 0) {
                    RCLCPP_WARN(this->get_logger(), "GStreamer 进程退出，PID: %d", gst_pid_);
                    if (WIFEXITED(status)) {
                        RCLCPP_WARN(this->get_logger(), "退出状态码: %d", WEXITSTATUS(status));
                    }
                    gst_pid_ = -1;
                    std::remove(PID_FILE);
                }

                if (rclcpp::ok()) {
                    RCLCPP_INFO(this->get_logger(), "等待 3 秒后重试启动 GStreamer...");
                    std::this_thread::sleep_for(std::chrono::seconds(3));
                }
            }
        }).detach();
    }

    void start_gstreamer(const std::string & command) {
        pid_t pid = fork();
        if (pid == 0) {
            // 调试用
            if (const char* env_p = std::getenv("RTSP_SOURCE")) {
                std::cout << "RTSP_SOURCE=" << env_p << std::endl;
            }

    
            execl("/bin/sh", "sh", "-c", command.c_str(), nullptr);
            _exit(EXIT_FAILURE);
        } else if (pid > 0) {
            gst_pid_ = pid;
            std::ofstream f(PID_FILE);
            f << pid;
            RCLCPP_INFO(this->get_logger(), "GStreamer 启动成功，PID: %d", pid);
        } else {
            RCLCPP_ERROR(this->get_logger(), "fork 失败，GStreamer 启动失败。");
        }
    }

void cleanup() {
    if (gst_pid_ > 0) {

        RCLCPP_INFO(this->get_logger(), "终止 GStreamer 流，PID: %d", gst_pid_);

        // // 先尝试优雅终止
        // kill(gst_pid_, SIGTERM); 
        // // 等待5秒
        // for (int i = 0; i < 5; ++i) {
        //     if (waitpid(gst_pid_, nullptr, WNOHANG) > 0) break;
        //     std::this_thread::sleep_for(1s);
        // }
        
        // 强制终止
        if (kill(gst_pid_, 0) == 0) {
            kill(gst_pid_, SIGKILL);
            waitpid(gst_pid_, nullptr, 0);
        }

        std::remove(PID_FILE);
        gst_pid_ = -1;
        RCLCPP_INFO(this->get_logger(), "GStreamer 已终止。");
    }
}
};

// main 函数
int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GStreamerManager>());
    rclcpp::shutdown();
    return 0;
}
