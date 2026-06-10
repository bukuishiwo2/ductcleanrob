#ifndef IMAGE2RTSP_IMAGE2RTSP_HPP
#define IMAGE2RTSP_IMAGE2RTSP_HPP

#include <cstdint>
#include <gst/gst.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <gst/app/gstappsrc.h>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>
#include <memory>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "image2rtsp/msg/rtsp_config_params.hpp"
#include <opencv2/opencv.hpp>

using namespace std;

class Image2rtsp;

struct SaveTask {
    cv::Mat image;
    std::string filename;
};

struct Mp4Recorder {
    cv::VideoWriter writer;
    std::string filename;
    bool is_recording{false};
    int frame_count{0};

    void start(const std::string& path, int width, int height, int fps) {
        if (is_recording) return;
        filename = path;
        int fourcc = cv::VideoWriter::fourcc('a', 'v', 'c', '1');
        writer.open(filename, fourcc, fps, cv::Size(width, height), true);
        if (!writer.isOpened()) {
            throw std::runtime_error("Failed to open VideoWriter for " + filename);
        }
        is_recording = true;
        frame_count = 0;
    }

    void write_frame(const cv::Mat& frame) {
        if (!is_recording || !writer.isOpened()) return;
        writer.write(frame);
        frame_count++;
    }

    void stop() {
        if (!is_recording) return;
        is_recording = false;
        if (writer.isOpened()) {
            writer.release();
        }
    }

    bool active() const { return is_recording; }
    bool is_open() const { return is_recording && writer.isOpened(); }
};

struct StreamConfig {
    Image2rtsp *owner{nullptr};

    string name;
    string source_type;
    string topic;
    string device;
    string mountpoint;
    string pipeline;
    bool compressed;
    uint framerate;
    int qos_depth;
    int width;
    int height;
    int bitrate;
    int8_t channel_id{0};  // 1=主路, 2=副路

    GstAppSrc *appsrc{nullptr};
    std::mutex appsrc_mutex;

    std::atomic<bool> caps_set{false};
    uint32_t last_width{0};
    uint32_t last_height{0};
    std::string last_encoding;

    bool pts_base_set{false};
    rclcpp::Time pts_base_ros{0, 0, RCL_ROS_TIME};
    GstClockTime pts_base_gst{0};
    GstClockTime pts_last_gst{0};
    std::chrono::steady_clock::time_point pts_last_steady;
    std::mutex pts_mutex;

    bool throttling_initialized{false};
    rclcpp::Time next_push_ros_time{0, 0, RCL_ROS_TIME};
    std::chrono::steady_clock::time_point next_push_steady_time;

    std::atomic<bool> force_keyframe{false};
    std::atomic<int> prime_frames_left{0};

    // 诊断计数 (周期性汇总, 便于定位无画面)
    std::atomic<uint64_t> diag_frames_on_topic{0};
    std::atomic<uint64_t> diag_skip_wrong_channel{0};
    std::atomic<uint64_t> diag_skip_no_appsrc{0};
    std::atomic<uint64_t> diag_skip_throttle{0};
    std::atomic<uint64_t> diag_skip_caps_fail{0};
    std::atomic<uint64_t> diag_skip_buf_fail{0};
    std::atomic<uint64_t> diag_push_ok{0};
    std::atomic<uint64_t> diag_push_fail{0};
    std::atomic<int> diag_last_push_flow{-999};

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr subscription_compressed_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;

    std::thread save_thread;
    std::mutex save_mutex;
    std::condition_variable save_cv;
    std::deque<SaveTask> save_queue;
    std::atomic<bool> save_running{false};
    static constexpr size_t kMaxSaveQueue = 8;

    Mp4Recorder mp4_recorder;
    std::string record_mode{"jpeg"};
};

class Image2rtsp : public rclcpp::Node {
public:
    Image2rtsp();
    ~Image2rtsp();

    int8_t active_channel() const { return active_channel_.load(); }

    GstRTSPServer *rtsp_server;

private:
    string port;
    bool local_only;
    string default_pipeline_template;
    string camera_pipeline_template;
    vector<shared_ptr<StreamConfig>> streams;

    std::atomic<int8_t> active_channel_{1};
    std::atomic<bool> active_is_record_{false};
    rclcpp::Subscription<image2rtsp::msg::RtspConfigParams>::SharedPtr config_sub_;
    rclcpp::TimerBase::SharedPtr diag_timer_;

    void log_stream_diagnostics();
    void video_mainloop_start();
    void rtsp_server_add_url(const char *url, const char *sPipeline, StreamConfig *config);
    void setup_streams();
    void setup_config_subscription();
    void rtsp_config_callback(const image2rtsp::msg::RtspConfigParams::SharedPtr msg);
    void setup_topic_stream(shared_ptr<StreamConfig> config);
    void setup_camera_stream(shared_ptr<StreamConfig> config);
    string replace_pipeline_placeholders(const string& pipeline_template, shared_ptr<StreamConfig> config);

    void topic_callback(const sensor_msgs::msg::Image::SharedPtr msg, shared_ptr<StreamConfig> config);
    void compressed_topic_callback(const sensor_msgs::msg::CompressedImage::SharedPtr msg, shared_ptr<StreamConfig> config);

    void start_save_worker(shared_ptr<StreamConfig> config);
    void stop_save_worker(shared_ptr<StreamConfig> config);
    void enqueue_save(shared_ptr<StreamConfig> config, cv::Mat image, const std::string& filename);

    GstClockTime compute_pts(shared_ptr<StreamConfig> config, const rclcpp::Time& stamp);
    bool should_drop_frame(shared_ptr<StreamConfig> config, const rclcpp::Time& stamp);

    uint extract_framerate(const std::string& pipeline, uint default_framerate);
    GstRTSPServer *rtsp_server_create(const string &port, const bool local_only);
    GstCaps *gst_caps_new_from_image(const sensor_msgs::msg::Image::SharedPtr &msg, uint framerate);
};

static void media_configure(GstRTSPMediaFactory *factory, GstRTSPMedia *media, gpointer user_data);
static void media_prepared(GstRTSPMedia *media, gpointer user_data);
static void media_unprepared(GstRTSPMedia *media, gpointer user_data);
static void force_encoder_keyframe(StreamConfig *config, GstAppSrc *appsrc);
static void *mainloop(void *arg);
static gboolean session_cleanup(gpointer user_data);

#endif // IMAGE2RTSP_IMAGE2RTSP_HPP
