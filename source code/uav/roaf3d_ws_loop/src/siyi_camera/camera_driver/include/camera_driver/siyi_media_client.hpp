#ifndef SIYI_MEDIA_CLIENT_HPP
#define SIYI_MEDIA_CLIENT_HPP

#include <chrono>
#include <string>

class SiyiMediaClient {
public:
    struct Config {
        bool enable = false;

        // Example:
        // http://192.168.144.30:82/cgi-bin/media.cgi
        std::string base_url;

        // Example:
        // /home/khadas/zt6_photos
        std::string save_dir;

        int wait_after_photo_ms = 800;
        int poll_timeout_ms = 5000;
        int poll_interval_ms = 300;

        long http_timeout_sec = 10;
    };

    SiyiMediaClient() = default;
    explicit SiyiMediaClient(const Config& config);

    void configure(const Config& config);

    bool enabled() const {
        return config_.enable;
    }

    const Config& config() const {
        return config_;
    }

    // 查询当前最新图片 URL。
    bool get_latest_image_url(std::string& image_url,
                              std::string& error_msg) const;

    // 下载指定 URL 到本地路径。
    bool download_file(const std::string& file_url,
                       const std::string& save_path,
                       std::string& error_msg) const;

    // 拍照后等待新图片出现，并下载到本地。
    // before_url 是拍照前查询到的最新图片 URL，用于避免下载旧图。
    bool save_latest_photo_after_capture(const std::string& before_url,
                                         std::string& saved_path,
                                         std::string& error_msg) const;

    // 生成本地保存路径。
    std::string make_photo_save_path(const std::string& model_name = "siyi") const;

private:
    Config config_;

private:
    static size_t write_to_string_callback(void* contents,
                                           size_t size,
                                           size_t nmemb,
                                           void* userp);

    static size_t write_to_file_callback(void* contents,
                                         size_t size,
                                         size_t nmemb,
                                         void* userp);

    bool http_get(const std::string& url,
                  std::string& response,
                  std::string& error_msg) const;

    static std::string join_url_path(const std::string& base,
                                     const std::string& path);
};

#endif