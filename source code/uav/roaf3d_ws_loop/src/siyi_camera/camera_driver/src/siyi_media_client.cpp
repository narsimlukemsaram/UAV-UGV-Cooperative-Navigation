#include "camera_driver/siyi_media_client.hpp"

#include <curl/curl.h>
#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <thread>

using json = nlohmann::json;

SiyiMediaClient::SiyiMediaClient(const Config& config)
    : config_(config) {}

void SiyiMediaClient::configure(const Config& config) {
    config_ = config;
}

size_t SiyiMediaClient::write_to_string_callback(void* contents,
                                                 size_t size,
                                                 size_t nmemb,
                                                 void* userp) {
    const size_t total_size = size * nmemb;

    auto* buffer = static_cast<std::string*>(userp);
    if (!buffer) {
        return 0;
    }

    buffer->append(static_cast<char*>(contents), total_size);
    return total_size;
}

size_t SiyiMediaClient::write_to_file_callback(void* contents,
                                               size_t size,
                                               size_t nmemb,
                                               void* userp) {
    const size_t total_size = size * nmemb;

    auto* out_file = static_cast<std::ofstream*>(userp);
    if (!out_file || !out_file->is_open()) {
        return 0;
    }

    out_file->write(static_cast<char*>(contents),
                    static_cast<std::streamsize>(total_size));

    if (!out_file->good()) {
        return 0;
    }

    return total_size;
}

bool SiyiMediaClient::http_get(const std::string& url,
                               std::string& response,
                               std::string& error_msg) const {
    response.clear();
    error_msg.clear();

    CURL* curl = curl_easy_init();
    if (!curl) {
        error_msg = "curl_easy_init failed";
        return false;
    }

    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, &SiyiMediaClient::write_to_string_callback);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, config_.http_timeout_sec);
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
    curl_easy_setopt(curl, CURLOPT_VERBOSE, 0L);

    CURLcode res = curl_easy_perform(curl);

    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

    if (res != CURLE_OK) {
        error_msg = std::string("curl GET failed: ") + curl_easy_strerror(res);
        curl_easy_cleanup(curl);
        return false;
    }

    curl_easy_cleanup(curl);

    if (http_code != 0 && http_code != 200) {
        error_msg = "HTTP GET failed, code=" + std::to_string(http_code);
        return false;
    }

    if (response.empty()) {
        error_msg = "HTTP GET response is empty";
        return false;
    }

    return true;
}

bool SiyiMediaClient::download_file(const std::string& file_url,
                                    const std::string& save_path,
                                    std::string& error_msg) const {
    error_msg.clear();

    if (file_url.empty()) {
        error_msg = "file_url is empty";
        return false;
    }

    if (save_path.empty()) {
        error_msg = "save_path is empty";
        return false;
    }

    const std::filesystem::path path(save_path);
    const auto parent = path.parent_path();

    if (!parent.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(parent, ec);
        if (ec) {
            error_msg = "failed to create directory " +
                        parent.string() +
                        ": " +
                        ec.message();
            return false;
        }
    }

    std::ofstream out_file(save_path, std::ios::binary);
    if (!out_file.is_open()) {
        error_msg = "failed to open file for writing: " + save_path;
        return false;
    }

    CURL* curl = curl_easy_init();
    if (!curl) {
        error_msg = "curl_easy_init failed";
        return false;
    }

    curl_easy_setopt(curl, CURLOPT_URL, file_url.c_str());
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, &SiyiMediaClient::write_to_file_callback);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &out_file);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, config_.http_timeout_sec);
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
    curl_easy_setopt(curl, CURLOPT_VERBOSE, 0L);

    CURLcode res = curl_easy_perform(curl);

    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

    curl_easy_cleanup(curl);
    out_file.close();

    if (res != CURLE_OK) {
        error_msg = std::string("download failed: ") + curl_easy_strerror(res);
        return false;
    }

    if (http_code != 0 && http_code != 200) {
        error_msg = "download HTTP failed, code=" + std::to_string(http_code);
        return false;
    }

    std::error_code ec;
    const auto file_size = std::filesystem::file_size(save_path, ec);
    if (ec || file_size == 0) {
        error_msg = "downloaded file is empty or inaccessible: " + save_path;
        return false;
    }

    return true;
}

std::string SiyiMediaClient::join_url_path(const std::string& base,
                                           const std::string& path) {
    if (path.empty()) {
        return base;
    }

    if (path.rfind("http://", 0) == 0 ||
        path.rfind("https://", 0) == 0) {
        return path;
    }

    if (base.empty()) {
        return path;
    }

    if (base.back() == '/' && path.front() == '/') {
        return base + path.substr(1);
    }

    if (base.back() != '/' && path.front() != '/') {
        return base + "/" + path;
    }

    return base + path;
}

bool SiyiMediaClient::get_latest_image_url(std::string& image_url,
                                           std::string& error_msg) const {
    image_url.clear();
    error_msg.clear();

    if (config_.base_url.empty()) {
        error_msg = "media base_url is empty";
        return false;
    }

    std::string response;

    // Step 1: getdirectories
    const std::string url_a =
        config_.base_url + "/api/v1/getdirectories?media_type=0";

    if (!http_get(url_a, response, error_msg)) {
        error_msg = "getdirectories failed: " + error_msg;
        return false;
    }

    std::string path;

    try {
        const json j = json::parse(response);

        const int code = j.value("code", -1);
        if (code != 200) {
            error_msg = "getdirectories returned code=" + std::to_string(code);
            return false;
        }

        if (!j.contains("data") ||
            !j["data"].contains("directories") ||
            !j["data"]["directories"].is_array() ||
            j["data"]["directories"].empty()) {
            error_msg = "getdirectories response has no directories";
            return false;
        }

        path = j["data"]["directories"][0].value("path", "");
        if (path.empty()) {
            error_msg = "directory path is empty";
            return false;
        }
    } catch (const std::exception& e) {
        error_msg = std::string("parse getdirectories JSON failed: ") + e.what();
        return false;
    }

    // Step 2: getmediacount
    const std::string url_b =
        config_.base_url +
        "/api/v1/getmediacount?media_type=0&path=" +
        path;

    if (!http_get(url_b, response, error_msg)) {
        error_msg = "getmediacount failed: " + error_msg;
        return false;
    }

    int count = 0;

    try {
        const json j = json::parse(response);

        const int code = j.value("code", -1);
        if (code != 200) {
            error_msg = "getmediacount returned code=" + std::to_string(code);
            return false;
        }

        if (!j.contains("data") || !j["data"].contains("count")) {
            error_msg = "getmediacount response has no count";
            return false;
        }

        count = j["data"]["count"].get<int>();
        if (count <= 0) {
            error_msg = "no images found in directory";
            return false;
        }
    } catch (const std::exception& e) {
        error_msg = std::string("parse getmediacount JSON failed: ") + e.what();
        return false;
    }

    // Step 3: getmedialist, latest one
    const std::string url_c =
        config_.base_url +
        "/api/v1/getmedialist?media_type=0&path=" +
        path +
        "&start=" +
        std::to_string(count - 1) +
        "&count=1";

    if (!http_get(url_c, response, error_msg)) {
        error_msg = "getmedialist failed: " + error_msg;
        return false;
    }

    try {
        const json j = json::parse(response);

        const int code = j.value("code", -1);
        if (code != 200) {
            error_msg = "getmedialist returned code=" + std::to_string(code);
            return false;
        }

        if (!j.contains("data") ||
            !j["data"].contains("list") ||
            !j["data"]["list"].is_array() ||
            j["data"]["list"].empty()) {
            error_msg = "getmedialist response has no image list";
            return false;
        }

        std::string url = j["data"]["list"][0].value("url", "");
        if (url.empty()) {
            error_msg = "latest image url is empty";
            return false;
        }

        image_url = join_url_path(config_.base_url, url);
        return true;
    } catch (const std::exception& e) {
        error_msg = std::string("parse getmedialist JSON failed: ") + e.what();
        return false;
    }
}

std::string SiyiMediaClient::make_photo_save_path(const std::string& model_name) const {
    const auto now = std::chrono::system_clock::now();
    const auto now_time_t = std::chrono::system_clock::to_time_t(now);

    const auto ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()).count() % 1000;

    std::tm tm_now{};
    localtime_r(&now_time_t, &tm_now);

    std::ostringstream oss;
    oss << config_.save_dir << "/"
        << model_name << "_"
        << std::put_time(&tm_now, "%Y%m%d_%H%M%S")
        << "_"
        << std::setw(3)
        << std::setfill('0')
        << ms
        << ".jpg";

    return oss.str();
}

bool SiyiMediaClient::save_latest_photo_after_capture(
    const std::string& before_url,
    std::string& saved_path,
    std::string& error_msg) const {
    saved_path.clear();
    error_msg.clear();

    if (!config_.enable) {
        error_msg = "photo save is disabled";
        return false;
    }

    if (config_.save_dir.empty()) {
        error_msg = "photo save_dir is empty";
        return false;
    }

    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(config_.poll_timeout_ms);

    std::string latest_url;
    std::string last_error;

    while (std::chrono::steady_clock::now() < deadline) {
        std::string current_error;

        if (get_latest_image_url(latest_url, current_error)) {
            if (!latest_url.empty() &&
                (before_url.empty() || latest_url != before_url)) {
                break;
            }
        } else {
            last_error = current_error;
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(config_.poll_interval_ms));
    }

    if (latest_url.empty()) {
        error_msg = "failed to get latest image url";
        if (!last_error.empty()) {
            error_msg += ": " + last_error;
        }
        return false;
    }

    if (!before_url.empty() && latest_url == before_url) {
        error_msg = "latest image url did not change after photo";
        return false;
    }

    saved_path = make_photo_save_path();

    if (!download_file(latest_url, saved_path, error_msg)) {
        return false;
    }

    return true;
}