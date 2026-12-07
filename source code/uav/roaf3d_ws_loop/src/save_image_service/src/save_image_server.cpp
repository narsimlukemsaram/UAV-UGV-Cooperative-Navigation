#include <string>
#include <memory>
#include <signal.h>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <sstream>
#include <iomanip>
#include <yaml-cpp/yaml.h>
#include <curl/curl.h>
#include <nlohmann/json.hpp>
#include <unistd.h>
#include <arpa/inet.h>
#include <fstream>
#include <iostream> 
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
// #include "base_interfaces/srv/save_image.hpp"   // 自定义服务的头文件
#include "camera/srv/save_image.hpp"

using json = nlohmann::json;


#define SERVER_IP "192.168.145.30"  // 相机的 IP 地址
#define SERVER_PORT 37260          // 相机的端口号
#define RECV_BUUF_SIZE 1024       // 接收缓冲区大小
#define BASE_URL "http://192.168.145.30:82/cgi-bin/media.cgi"   //web server的基础url

unsigned char recv_buf[RECV_BUUF_SIZE] = {0};  // 用于接收返回的数据

//捕捉 Ctrl+C 信号的处理函数
void signal_handler([[maybe_unused]] int signal){
    rclcpp::shutdown();
}

// 发送和接收十六进制功能帧的通用函数，参考例程得出，例程为C语言风格
bool send_receive_hex_frame(const char* server_ip, int server_port, unsigned char* send_buf, size_t send_len) {
    int sockfd;
    int recv_len;
    struct sockaddr_in send_addr, recv_addr;
    
    memset(recv_buf, 0, sizeof(recv_buf));//清零

    // 创建 UDP 套接字
    if ((sockfd = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
        perror("socket");
        return false;
    }

    // 设置接收超时时间为  秒
    struct timeval tv;
    tv.tv_sec = 2;
    tv.tv_usec = 0;
    setsockopt(sockfd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof(tv));


    // 设置目标 IP 和端口号
    memset(&send_addr, 0, sizeof(send_addr));
    send_addr.sin_family = AF_INET;
    send_addr.sin_addr.s_addr = inet_addr(server_ip);
    send_addr.sin_port = htons(server_port);

    // 发送数据帧
    socklen_t addr_len = sizeof(struct sockaddr_in);
    if (sendto(sockfd, send_buf, send_len, 0, (struct sockaddr *)&send_addr, addr_len) < 0) {
        perror("sendto");
        close(sockfd);
        return false;
    }

    // 接收返回数据
    recv_len = recvfrom(sockfd, recv_buf, RECV_BUUF_SIZE, 0, (struct sockaddr *)&recv_addr, &addr_len);
    if (recv_len < 0) {
        perror("recvfrom");
        close(sockfd);
        return false;
    }

    // 打印接收到的数据
    printf("Received HEX data: ");
    for (int i = 0; i < recv_len; i++) {
        printf("%02x ", recv_buf[i]);
    }
    printf("\n");

    // 关闭套接字
    close(sockfd);
    return true;
}

// 回调函数，用来接收服务器返回的响应数据（写入文件）
size_t WriteCallback_File(void* contents, size_t size, size_t nmemb, void* userp) {
    size_t total_size = size * nmemb;
    std::ofstream* out_file = static_cast<std::ofstream*>(userp);
    
    // 确保文件流有效
    if (out_file && out_file->is_open()) {
        try {
            out_file->write(static_cast<char*>(contents), total_size);  // 写入数据到文件
            return total_size;
        } catch (const std::exception& e) {
            std::cerr << "Error writing to file: " << e.what() << std::endl;
            return 0;  
        }
    } else {
        std::cerr << "File stream is not valid or not open!" << std::endl;
        return 0;  
    }
}


// 回调函数，用来接收服务器返回的响应数据（转换为字符串）
size_t WriteCallback_Buffer(void* contents, size_t size, size_t nmemb, void* userp) {
    size_t total_size = size * nmemb;
    std::string* buffer = static_cast<std::string*>(userp);
    buffer->append(static_cast<char*>(contents), total_size);  // 将数据追加到 buffer 中
    return total_size;
}


// 发送 HTTP GET 请求并获取响应数据（JSON 格式）
std::string send_http_get_request(const std::string& url) {
    CURL* curl;
    CURLcode res;
    std::string readBuffer;  // 存储响应数据

    // 初始化 libcurl
    CURLcode global_res = curl_global_init(CURL_GLOBAL_DEFAULT);
    if (global_res != CURLE_OK) {
        std::cerr << "Global init failed: " << curl_easy_strerror(global_res) << std::endl;
        return "";
    }

    // 创建一个新的 curl handler
    curl = curl_easy_init();
    if (!curl) {
        std::cerr << "Curl init failed." << std::endl;
        curl_global_cleanup();
        return "";
    }

    // 设置请求 URL
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_VERBOSE, 0L);// 1L启用详细输出（调试信息）,0L禁用

    // 设置回调函数来接收响应数据
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, WriteCallback_Buffer);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &readBuffer);  // 将响应数据存储到 readBuffer

    // 执行 GET 请求
    res = curl_easy_perform(curl);
    if (res != CURLE_OK) {
        std::cerr << "Curl request failed: " << curl_easy_strerror(res) << std::endl;
        curl_easy_cleanup(curl);
        curl_global_cleanup();
        return "";  // 请求失败时返回空字符串
    }

    // 清理 curl handler
    curl_easy_cleanup(curl);
    curl_global_cleanup();  // 清理 libcurl 库

    return readBuffer;  // 返回响应数据
}

// 下载文件并保存到指定路径
bool download_file(const std::string& file_url, const std::string& save_path) {
    CURL* curl;
    CURLcode res;

    // 打开文件进行二进制写入
    std::ofstream out_file(save_path, std::ios::binary);
    if (!out_file.is_open()) {
        std::cerr << "Failed to open file for writing: " << save_path << std::endl;
        return false;
    }

    // 初始化 libcurl
    CURLcode global_res = curl_global_init(CURL_GLOBAL_DEFAULT);
    if (global_res != CURLE_OK) {
        std::cerr << "Global init failed: " << curl_easy_strerror(global_res) << std::endl;
        return "";
    }

    // 创建一个新的 curl handler
    curl = curl_easy_init();
    if (!curl) {
        std::cerr << "Curl init failed." << std::endl;
        curl_global_cleanup();
        return "";
    }

    if (curl) {
        curl_easy_setopt(curl, CURLOPT_URL, file_url.c_str());  // 设置文件 URL
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, WriteCallback_File);  // 设置回调函数
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &out_file);  // 设置写入文件的数据目标

        // 设置超时时间（可选）
        curl_easy_setopt(curl, CURLOPT_TIMEOUT, 30L);  // 30 秒超时

        res = curl_easy_perform(curl);  // 执行文件下载

        if (res != CURLE_OK) {
            std::cerr << "Failed to download file: " << curl_easy_strerror(res) << std::endl;
            curl_easy_cleanup(curl);  // 清理 curl hanlder
            curl_global_cleanup();  // 清理 libcurl 库
            out_file.close();  // 关闭文件
            return false;
        }

        curl_easy_cleanup(curl);  // 清理 curl handler
    } else {
        std::cerr << "Failed to initialize CURL." << std::endl;
        curl_global_cleanup();  // 清理 libcurl 库
        out_file.close();  // 关闭文件
        return false;
    }

    out_file.close();  // 关闭文件
    std::cout << "Successfully downloaded file: " << save_path << std::endl;

    curl_global_cleanup();  // 清理 libcurl 库
    return true;  // 下载成功
}


// 获取最新存储的照片的 URL,共四步，其中path（图片目录路径），
//count（目录下图片数目）共用，response（响应json），
//url（web server接口），code（响应状态码）以abc排序
std::string get_latest_image_url() {
    std::string base_url = BASE_URL; 
    std::string path;
    int count;
    std::string latest_image_url;

    // 步骤1: 获取文件目录列表
    std::string url_a = base_url + "/api/v1/getdirectories?media_type=0";
    // std::cout << "DEBUG: url_a:\n" << url_a << std::endl;

    std::string response_a = send_http_get_request(url_a);
    // std::cout << "DEBUG: HTTP Response for getdirectories:\n" << response_a << std::endl;

    if (response_a.empty()) {
        std::cerr << "HTTP response for directories is empty!" << std::endl;
        return "";
    }

    try {
        json jsonResponse = json::parse(response_a);
        int code_a = jsonResponse["code"];
        if (code_a != 200) {
            std::cerr << "Failed to get directories. Error code: " << code_a << std::endl;
            return "";
        }

        path = jsonResponse["data"]["directories"][0]["path"];
        if (path.empty()) {
            std::cerr << "No valid path found." << std::endl;
            return "";
        }
    } catch (const std::exception &e) {
        std::cerr << "JSON parsing error in response_a: " << e.what() << std::endl;
        return "";
    }

    // 步骤2: 获取目录下文件个数
    std::string url_b = base_url + "/api/v1/getmediacount?media_type=0&path=" + path;
    std::string response_b = send_http_get_request(url_b);

    // std::cout << "DEBUG: HTTP Response for getmediacount:\n" << response_b << std::endl;

    if (response_b.empty()) {
        std::cerr << "HTTP response for media count is empty!" << std::endl;
        return "";
    }

    try {
        json jsonResponse_b = json::parse(response_b);
        int code_b = jsonResponse_b["code"];
        if (code_b != 200) {
            std::cerr << "Failed to get media count. Error code: " << code_b << std::endl;
            return "";
        }

        count = jsonResponse_b["data"]["count"];
        if (count == 0) {
            std::cerr << "No images found in the directory." << std::endl;
            return "";
        }
    } catch (const std::exception &e) {
        std::cerr << "JSON parsing error in response_b: " << e.what() << std::endl;
        return "";
    }

    // 步骤3: 获取文件列表
    std::string url_c = base_url + "/api/v1/getmedialist?media_type=0&path=" + path + "&start=" + std::to_string(count-1) + "&count=1";
    std::string response_c = send_http_get_request(url_c);

    // std::cout << "DEBUG: HTTP Response for getmedialist:\n" << response_c << std::endl;

    if (response_c.empty()) {
        std::cerr << "HTTP response for media list is empty!" << std::endl;
        return "";
    }

    try {
        json jsonResponse_c = json::parse(response_c);
        int code_c = jsonResponse_c["code"];
        if (code_c != 200) {
            std::cerr << "Failed to get media list. Error code: " << code_c << std::endl;
            return "";
        }

        // 确保data.list不是空数组
        if (!jsonResponse_c["data"].contains("list") || !jsonResponse_c["data"]["list"].is_array()) {
            std::cerr << "data.list is not an array or does not exist!" << std::endl;
            return "";
        }

        json media_list = jsonResponse_c["data"]["list"];
        if (media_list.empty()) {
            std::cerr << "data.list is empty, no images available!" << std::endl;
            return "";
        }

        // 访问第一个元素的 url 字段
        latest_image_url = media_list[0]["url"];
        if (latest_image_url.empty()) {
            std::cerr << "No valid image URL found in list!" << std::endl;
            return "";
        }
    } catch (const std::bad_alloc &e) {
        std::cerr << "Memory allocation failed: " << e.what() << std::endl;
        return "";
    } catch (const std::exception &e) {
        std::cerr << "JSON parsing error in response_c: " << e.what() << std::endl;
        return "";
    }

    std::cout << "latest image url:"<< latest_image_url << std::endl;

    return latest_image_url;
}

// 定义自定义节点类，继承自 rclcpp::Node
class CameraNode : public rclcpp::Node{
    public:
        
    //记得更改节点名
        CameraNode() : Node("save_image_service") {
            RCLCPP_INFO(this->get_logger(), "ROS_DOMAIN_ID=%s", std::getenv("ROS_DOMAIN_ID"));
            RCLCPP_INFO(this->get_logger(), "RMW_IMPLEMENTATION=%s", std::getenv("RMW_IMPLEMENTATION"));
            // 创建保存图片服务
            save_image_service_ = this->create_service<camera::srv::SaveImage>(
                "save_image",
                [this](const std::shared_ptr<camera::srv::SaveImage::Request> request,
                       std::shared_ptr<camera::srv::SaveImage::Response> response) {
                    this->save_image_callback(request, response);
                });
            
            
            RCLCPP_INFO(this->get_logger(), "CameraNode server start，wait for requests 12123");

            unsigned char follow_send_buf[] = {0x55, 0x66, 0x01, 0x01, 0x00, 0x00, 0x00, 0x0c, 0x04, 0xb0, 0x8e}; 
            //跟随模式
 
            send_receive_hex_frame(server_ip, server_port, follow_send_buf, sizeof(follow_send_buf));

                    

            unsigned char centre_send_buf[] = {0x55, 0x66, 0x01, 0x01, 0x00, 0x00, 0x00, 0x08, 0x01, 0xd1, 0x12}; 
            // 一键回中
            send_receive_hex_frame(server_ip, server_port, centre_send_buf, sizeof(centre_send_buf));




            // 当前状态
            unsigned char status_send_buf[] = {0x55, 0x66, 0x01, 0x00, 0x00, 0x00, 0x00, 0x0a, 0x0f, 0x75}; 
            send_receive_hex_frame(server_ip, server_port, status_send_buf, sizeof(status_send_buf));

            // 开始录像
            unsigned char record_send_buf[] = {0x55, 0x66, 0x01, 0x01, 0x00, 0x00, 0x00, 0x0c, 0x02, 0x76, 0xee}; 
            send_receive_hex_frame(server_ip, server_port, record_send_buf, sizeof(record_send_buf));

            // 当前状态

            send_receive_hex_frame(server_ip, server_port, status_send_buf, sizeof(status_send_buf));


            if (recv_buf[11] == 0x01) {
                RCLCPP_INFO(this->get_logger(), "正在录像中");
            }
            else
            {
                RCLCPP_ERROR(this->get_logger(), "录像失败");
            }

            RCLCPP_INFO(this->get_logger(), "init save_image_server ok");



        }
    
        ~CameraNode() {
            // // 确保在析构时释放资源
    
            // 当前状态
            unsigned char status_send_buf[] = {0x55, 0x66, 0x01, 0x00, 0x00, 0x00, 0x00, 0x0a, 0x0f, 0x75}; 
            send_receive_hex_frame(server_ip, server_port, status_send_buf, sizeof(status_send_buf));
            if (recv_buf[11] == 0x01) {
                RCLCPP_INFO(this->get_logger(), "正在录像中");
                // 停止录像
                unsigned char record_send_buf[] = {0x55, 0x66, 0x01, 0x01, 0x00, 0x00, 0x00, 0x0c, 0x02, 0x76, 0xee}; 
                send_receive_hex_frame(server_ip, server_port, record_send_buf, sizeof(record_send_buf));


                send_receive_hex_frame(server_ip, server_port, status_send_buf, sizeof(status_send_buf));
                if (recv_buf[11] == 0x00)
                {
                    RCLCPP_INFO(this->get_logger(), "录像已停止");
                }
            }
            

            RCLCPP_INFO(this->get_logger(), "CameraNode shutdown");
        }
    private:
        // 成员变量
        // 使用宏定义的服务器 IP 和端口号
        const char* server_ip = SERVER_IP;  // 云台相机提供的 IP 地址
        int server_port = SERVER_PORT;      // 云台相机提供的端口号
        
        // 保存图片服务
        rclcpp::Service<camera::srv::SaveImage>::SharedPtr save_image_service_;
    
        // 拍照并保存图片的逻辑
        bool save_image(const std::string &filename) {
    

            // 发送的十六进制数据帧，实现拍照功能
            unsigned char send_buf[] = {0x55, 0x66, 0x01, 0x01, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x34, 0xce}; 
    
            //打印udp通信是否成功
            if (send_receive_hex_frame(server_ip, server_port, send_buf, sizeof(send_buf))) {
                RCLCPP_INFO(this->get_logger(), "UDP-based communication success!");
                std::cout << "UDP-based communication success!" << std::endl;
            } else {
                RCLCPP_ERROR(this->get_logger(), "UDP-based communication failed!");
                std::cerr << "UDP-based communication failed!" << std::endl;
            }
    
    
        //获得最近拍下照片的url
            std::string latest_image_url = get_latest_image_url();
    
            //将最近拍下照片放到指定路径
            return download_file(latest_image_url, filename);
        }
    
        // 保存图片的回调函数
        void save_image_callback(const std::shared_ptr<camera::srv::SaveImage::Request> request,
                                 std::shared_ptr<camera::srv::SaveImage::Response> response) {
    
    
            // 加载 YAML 配置文件
            RCLCPP_INFO(this->get_logger(),"start save");
            std::string config_path= "/home/khadas/roaf3d_ws_loop/src/camera/config/config.yaml";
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
    
            std::string filename = "/home/khadas/camera_" + prior_filename + "/" + timestamp.str() + ".jpg";
    
            // 如果请求中指定了路径，使用请求的路径，否则使用生成的文件名
            std::string final_filename = request->file_path.empty() ? filename : request->file_path;
    
            // 获取文件夹路径（去除文件名部分）
            std::string folder_path = final_filename.substr(0, final_filename.find_last_of('/'));

            std::cout << "Path of new photo :" << final_filename <<std::endl;
    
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
        }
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
    // std::string url = get_latest_image_url();
    // std::cout << "latest image url:"<< url << std::endl;