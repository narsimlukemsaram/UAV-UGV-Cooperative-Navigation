#include <string>
#include <memory>
#include <signal.h>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <sstream>
#include <iomanip>
#include <yaml-cpp/yaml.h>


#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "cv_bridge/cv_bridge.h"
#include "image_transport/image_transport.hpp"
#include "opencv2/opencv.hpp"
#include "camera/srv/save_image.hpp"  // 自定义服务的头文件


cv::Mat current_frame;  // 保存图片的矩阵

// 捕捉 Ctrl+C 信号的处理函数
void signal_handler([[maybe_unused]] int signal) {
    
    rclcpp::shutdown();
}

// 定义自定义节点类，继承自 rclcpp::Node
class CameraNode : public rclcpp::Node {
public:
    

    CameraNode() : Node("usb_cam_forward"), frame_count_(0) {

        // 声明参数

        this->declare_parameter<std::string>("CONFIG", "");
        this->declare_parameter<bool>("show_video", false);
        this->declare_parameter<float>("fps", 30.0);

        // 获取参数

        this->get_parameter("CONFIG", CONFIG_);
        this->get_parameter("fps", fps_);
        this->get_parameter("show_video", show_video_);

        // 创建保存图片服务
        save_image_service_ = this->create_service<camera::srv::SaveImage>("save_image", std::bind(&CameraNode::save_image_callback, this, std::placeholders::_1, std::placeholders::_2));

        std::string gst_pipeline = CONFIG_;

        RCLCPP_INFO(this->get_logger(), "GStreamer pipeline: %s", gst_pipeline.c_str());

        cap_.open(gst_pipeline, cv::CAP_GSTREAMER);
        // 添加 1 秒的延迟
        std::this_thread::sleep_for(std::chrono::seconds(1));

        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "Can't Open Camera ...");
            rclcpp::shutdown();
            return;
        }

        // 设置显示窗口的大小
        display_width_ = 1280;
        display_height_ = 720;

        // // 创建定时器，每隔33ms（约30 FPS）执行一次

        if(show_video_){
            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(int(1000.0/fps_)), std::bind(&CameraNode::capture_frame, this));

        }
        // 初始化开始时间
        start_time_ = std::chrono::high_resolution_clock::now();
        // 创建存储图像的目录
        std::filesystem::create_directory("image_capture");
    }

    ~CameraNode() {
        // 确保在析构时释放资源
        cap_.release();
        cv::destroyAllWindows();

        RCLCPP_INFO(this->get_logger(), "CameraNode shutdown");
    }
private:
    // 成员变量
    cv::VideoCapture cap_;
    std::string device_,enc_,IP_,CONFIG_;
    int width_, height_, framerate_, bitrate_;
    bool show_video_;
    int PORT_;
    int display_width_, display_height_;
    int frame_count_;
    float fps_;
    std::chrono::time_point<std::chrono::high_resolution_clock> start_time_;

    // 定时器
    rclcpp::TimerBase::SharedPtr timer_;

    // 保存图片服务
    rclcpp::Service<camera::srv::SaveImage>::SharedPtr save_image_service_;


    // 定时器回调函数
    void capture_frame() {
        cv::Mat image, resized_image;

        cap_ >> image;
        if (image.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Can't Rev. Video Frames ...");
            rclcpp::shutdown();
            return;
        }

        // 更新 current_frame
        current_frame = image;  //使用的是地址

        if (show_video_) {
            // 将 NV12 格式的图像转换为 BGR 格式
            cv::Mat bgr_image;

            // if (image.type() == CV_8UC1) {  // 如果图像是 NV12 格式
            //     cv::cvtColor(image, bgr_image, cv::COLOR_YUV2BGR_NV12);
            // } else {
            //     bgr_image = image;  // 如果已经是 BGR 格式，直接使用
            // }

            bgr_image = image;

            // 调整图像的显示尺寸
            cv::resize(bgr_image, resized_image, cv::Size(display_width_, display_height_));
            // 显示捕获并调整后的图像
            cv::imshow("Captured Video", resized_image);
            if (cv::waitKey(1) == 27) {  // 按下 ESC 键退出
                rclcpp::shutdown();
            }
        }

        // 计算并显示 FPS
        frame_count_++;
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> elapsed = end_time - start_time_;

        if (elapsed.count() >= 1.0) {  // 更新一次
            double fps = frame_count_ / elapsed.count();
            RCLCPP_INFO_STREAM(this->get_logger(), "FPS: " << fps);
            frame_count_ = 0;
            start_time_ = end_time;
        }
    }


    // 保存图片的逻辑
    bool save_image(const std::string &filename) {
        cv::Mat image, current_frame;
        RCLCPP_INFO(this->get_logger(), "waiting...");
        cap_ >> current_frame;

        if (!current_frame.empty()) {
            // 将 NV12 格式的图像转换为 BGR 格式
            cv::Mat bgr_image;


            // if (current_frame.type() == CV_8UC1) {  // 如果图像是 NV12 格式
            //     cv::cvtColor(current_frame, bgr_image, cv::COLOR_YUV2BGR_NV12);
            // } else {
            //     bgr_image = current_frame;  // 如果已经是 BGR 格式，直接使用
            // }


            bgr_image = current_frame;


            cv::imwrite(filename, bgr_image);
            RCLCPP_INFO(this->get_logger(), "Image saved as %s", filename.c_str());
            return true;
        } else {
            RCLCPP_WARN(this->get_logger(), "No image available to save.");
            return false;
        }
    }

    // 保存图片的回调函数
    void save_image_callback(const std::shared_ptr<camera::srv::SaveImage::Request> request,
                             std::shared_ptr<camera::srv::SaveImage::Response> response) {

        // 1. 加载新的 YAML 配置文件
        std::string config_path = "/home/khadas/roaf3d_ws_loop/src/camera/config/new_config.yaml";
        YAML::Node config;
        try {
            config = YAML::LoadFile(config_path);
        } catch (const YAML::BadFile& e) {
            RCLCPP_ERROR(this->get_logger(), "配置文件 new_config.yaml 加载失败: %s", e.what());
            response->success = false;
            response->message = "Config file not found.";
            return;
        }

        // 2. 从配置文件中读取 map 和 time 时间戳
        if (!config["map"] || !config["time"]) {
            RCLCPP_ERROR(this->get_logger(), "配置文件中缺少 map 或 time 字段。");
            response->success = false;
            response->message = "Missing fields in config.";
            return;
        }
        std::string map_ts = config["map"].as<std::string>();
        std::string time_ts = config["time"].as<std::string>();

        // 3. 获取当前拍照的精确时间戳（用于文件名，防止重复）
        auto now = std::chrono::system_clock::now();
        auto duration = now.time_since_epoch();
        long seconds = std::chrono::duration_cast<std::chrono::seconds>(duration).count();
        long microseconds = std::chrono::duration_cast<std::chrono::microseconds>(duration).count() % 1000000;

        std::ostringstream ss_filename;
        ss_filename << seconds << "_" << microseconds << ".jpg";

        // 4. 拼接存储路径：/home/khadas/prior_photos/map时间戳/camera_time时间戳/
        // 注意：这里使用了 std::filesystem 来处理路径，更加安全
        std::filesystem::path base_path = "/home/khadas/prior_photos";
        std::filesystem::path target_dir = base_path / map_ts / ("camera_" + time_ts);
        std::filesystem::path final_path = target_dir / ss_filename.str();

        // 如果请求中指定了路径（用于调试），则覆盖生成的路径，否则使用自动生成的
        std::string final_filename = request->file_path.empty() ? final_path.string() : request->file_path;
        
        // 重新获取文件夹路径以便创建目录
        std::string folder_path = final_filename.substr(0, final_filename.find_last_of('/'));

        // 5. 检查并创建多级文件夹 (扫描或重定位时如果文件夹不存在会自动创建)
        if (!std::filesystem::exists(folder_path)) {
            try {
                // create_directories 会递归创建不存在的所有父目录
                std::filesystem::create_directories(folder_path);
                RCLCPP_INFO(this->get_logger(), "已创建目录结构: %s", folder_path.c_str());
            } catch (const std::filesystem::filesystem_error& e) {
                RCLCPP_ERROR(this->get_logger(), "无法创建目录: %s", e.what());
                response->success = false;
                response->message = "Failed to create directory.";
                return;
            }
        }

        // 6. 执行保存逻辑
        if (save_image(final_filename)) {
            response->success = true;
            response->message = "Image saved to: " + final_filename;
        } else {
            RCLCPP_ERROR(this->get_logger(), "图片保存失败");
            response->success = false;
            response->message = "Hardware capture failed.";
        }
    }
    /* // 保存图片的回调函数
    void save_image_callback(const std::shared_ptr<camera::srv::SaveImage::Request> request,
                             std::shared_ptr<camera::srv::SaveImage::Response> response) {


        // 加载 YAML 配置文件

        std::string config_path="/home/khadas/roaf3d_ws_loop/src/camera/config/config.yaml";
        YAML::Node config;
        try {
            config = YAML::LoadFile(config_path);
        } catch (const YAML::BadFile& e) {
            std::cerr << "配置文件加载失败: " << e.what() << std::endl;
            return;
        }

        // 从配置文件中读取 priorfilename
        if (!config["priorfilename"]) {
            std::cerr << "配置文件中缺少 priorfilename 字段。" << std::endl;
            return;
        }
        std::string prior_filename = config["priorfilename"].as<std::string>();

        // 获取当前时间戳（秒和微秒形式）
        auto now = std::chrono::system_clock::now();
        auto duration = now.time_since_epoch();
        long seconds = std::chrono::duration_cast<std::chrono::seconds>(duration).count();
        long microseconds = std::chrono::duration_cast<std::chrono::microseconds>(duration).count() % 1000000;

        // 格式化时间戳为 "秒_微秒" 的字符串
        std::ostringstream timestamp;
        timestamp << seconds << "_" << microseconds;

        std::string filename = "/home/khadas/prior_photos/camera_" + prior_filename + "/" + timestamp.str() + ".jpg";

        // 如果请求中指定了路径，使用请求的路径，否则使用生成的文件名
        std::string final_filename = request->file_path.empty() ? filename : request->file_path;

        // 获取文件夹路径（去除文件名部分）
        std::string folder_path = final_filename.substr(0, final_filename.find_last_of('/'));

        // 检查文件夹是否存在，如果不存在则创建文件夹
        if (!std::filesystem::exists(folder_path)) {
            try {
                std::filesystem::create_directories(folder_path);  // 创建文件夹
                RCLCPP_INFO(this->get_logger(), "Created directory: %s", folder_path.c_str());
            } catch (const std::filesystem::filesystem_error& e) {
                RCLCPP_ERROR(this->get_logger(), "Failed to create directory: %s", e.what());
                response->success = false;
                response->message = "Failed to create directory.";
                return;
            }
        }

        if (save_image(final_filename)) {
            response->success = true;
            response->message = "Image saved as " + final_filename;
        } else {
            RCLCPP_ERROR(this->get_logger(), "save failed");
            response->success = false;
            response->message = "No image available to save.";
        }
    } */
// ros2 service call /save_image camera/srv/SaveImage "{file_path: '/home/khadas/save_test/test.png'}"

};

int main(int argc, char **argv) {
    // 初始化 ROS 2 节点
    rclcpp::init(argc, argv);

    // 捕捉 Ctrl+C 信号
    signal(SIGINT, signal_handler);

    // 创建 CameraNode 并通过 rclcpp::spin 运行
    auto node = std::make_shared<CameraNode>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
