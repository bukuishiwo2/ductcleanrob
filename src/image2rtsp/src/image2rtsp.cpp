#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <gst/gst.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <gst/app/gstappsrc.h>
#include "../include/image2rtsp.hpp"

#include <iostream>
#include <chrono>
#include <memory>

using std::placeholders::_1;

Image2rtsp::Image2rtsp() : Node("image2rtsp") {
    auto start = std::chrono::steady_clock::now();

    this->declare_parameter("port", "8554");
    this->declare_parameter("local_only", false);
    this->declare_parameter("use_sensor_qos", true);

    this->declare_parameter("default_pipeline_template", R"(
        ( appsrc name=imagesrc do-timestamp=true min-latency=0 max-latency=0 max-bytes=1000 is-live=true !
        videoconvert !
        videoscale !
        video/x-raw, framerate={FRAMERATE}/1, width={WIDTH}, height={HEIGHT} !
        x264enc name=venc tune=zerolatency speed-preset=medium bitrate={BITRATE} key-int-max=15 intra-refresh=true !
        video/x-h264, profile=baseline !
        rtph264pay name=pay0 pt=96 )
    )");

    this->declare_parameter("camera_pipeline_template", R"(
        ( v4l2src device={DEVICE} !
        videoconvert !
        videoscale !
        video/x-raw, framerate={FRAMERATE}/1, width={WIDTH}, height={HEIGHT} !
        x264enc name=venc tune=zerolatency speed-preset=medium bitrate={BITRATE} key-int-max=15 intra-refresh=true !
        video/x-h264, profile=baseline !
        rtph264pay name=pay0 pt=96 )
    )");

    this->declare_parameter("streams", vector<string>());
    this->declare_parameter("config_topic", "/robot/control/rtsp_config");
    this->declare_parameter("diag_log_interval_sec", 5.0);

    port = this->get_parameter("port").as_string();
    local_only = this->get_parameter("local_only").as_bool();
    default_pipeline_template = this->get_parameter("default_pipeline_template").as_string();
    camera_pipeline_template = this->get_parameter("camera_pipeline_template").as_string();

    video_mainloop_start();
    rtsp_server = rtsp_server_create(port, local_only);

    setup_streams();
    setup_config_subscription();

    const double diag_interval = this->get_parameter("diag_log_interval_sec").as_double();
    if (diag_interval > 0.0) {
        diag_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(diag_interval),
            std::bind(&Image2rtsp::log_stream_diagnostics, this));
        RCLCPP_INFO(this->get_logger(),
                    "RTSP diagnostics enabled (interval=%.1fs)", diag_interval);
    }

    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    RCLCPP_INFO(this->get_logger(), "image2rtsp initialized with %zu streams in %ld ms",
                streams.size(), duration.count());
}

Image2rtsp::~Image2rtsp() {
    for (auto &cfg : streams) {
        stop_save_worker(cfg);
    }
}

void Image2rtsp::setup_streams() {
    auto stream_names = this->get_parameter("streams").as_string_array();

    for (const auto& stream_name : stream_names) {
        auto config = std::make_shared<StreamConfig>();
        config->owner = this;
        config->name = stream_name;

        string prefix = "streams." + stream_name + ".";

        this->declare_parameter(prefix + "source_type", "topic");
        this->declare_parameter(prefix + "topic", "/camera/color/image_raw");
        this->declare_parameter(prefix + "device", "/dev/video0");
        this->declare_parameter(prefix + "mountpoint", "/stream");
        this->declare_parameter(prefix + "compressed", false);
        this->declare_parameter(prefix + "record_mode", "mp4");
        this->declare_parameter(prefix + "qos_depth", 10);
        this->declare_parameter(prefix + "width", 1280);
        this->declare_parameter(prefix + "height", 720);
        this->declare_parameter(prefix + "framerate", 30);
        this->declare_parameter(prefix + "bitrate", 2000);
        this->declare_parameter(prefix + "channel_id", 0);

        config->source_type = this->get_parameter(prefix + "source_type").as_string();
        config->topic = this->get_parameter(prefix + "topic").as_string();
        config->device = this->get_parameter(prefix + "device").as_string();
        config->mountpoint = this->get_parameter(prefix + "mountpoint").as_string();
        config->compressed = this->get_parameter(prefix + "compressed").as_bool();
        config->record_mode = this->get_parameter(prefix + "record_mode").as_string();
        config->qos_depth = this->get_parameter(prefix + "qos_depth").as_int();
        config->width = this->get_parameter(prefix + "width").as_int();
        config->height = this->get_parameter(prefix + "height").as_int();
        config->framerate = this->get_parameter(prefix + "framerate").as_int();
        config->bitrate = this->get_parameter(prefix + "bitrate").as_int();
        config->channel_id = static_cast<int8_t>(this->get_parameter(prefix + "channel_id").as_int());

        if (config->source_type == "camera") {
            config->pipeline = replace_pipeline_placeholders(camera_pipeline_template, config);
            setup_camera_stream(config);
        } else {
            config->pipeline = replace_pipeline_placeholders(default_pipeline_template, config);
            config->callback_group_ = this->create_callback_group(
                rclcpp::CallbackGroupType::MutuallyExclusive);
            setup_topic_stream(config);
        }

        rtsp_server_add_url(config->mountpoint.c_str(), config->pipeline.c_str(),
                           config->source_type == "camera" ? nullptr : config.get());

        streams.push_back(config);

        RCLCPP_INFO(this->get_logger(), "Stream '%s' (channel=%d) at rtsp://%s:%s%s",
                    config->name.c_str(), config->channel_id,
                    gst_rtsp_server_get_address(rtsp_server),
                    port.c_str(), config->mountpoint.c_str());
    }
}

void Image2rtsp::setup_config_subscription() {
    const string config_topic = this->get_parameter("config_topic").as_string();
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.reliable();

    config_sub_ = this->create_subscription<image2rtsp::msg::RtspConfigParams>(
        config_topic, qos,
        std::bind(&Image2rtsp::rtsp_config_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
                "Subscribed to RtspConfigParams on '%s' (default channel=%d)",
                config_topic.c_str(), active_channel_.load());
}

void Image2rtsp::rtsp_config_callback(const image2rtsp::msg::RtspConfigParams::SharedPtr msg) {
    const int8_t prev_ch = active_channel_.load();
    const bool prev_rec = active_is_record_.load();
    if (msg->channel != prev_ch) {
        active_channel_.store(msg->channel);
    }
    if (msg->is_record != prev_rec) {
        active_is_record_.store(msg->is_record);
    }
    if (msg->channel != prev_ch || msg->is_record != prev_rec) {
        RCLCPP_INFO(this->get_logger(),
                    "RtspConfig: channel %d->%d, is_record %s->%s",
                    prev_ch, msg->channel,
                    prev_rec ? "true" : "false",
                    msg->is_record ? "true" : "false");
    }
}

void Image2rtsp::log_stream_diagnostics() {
    const int8_t ch = active_channel_.load();
    RCLCPP_INFO(this->get_logger(),
                "=== RTSP diag (active_channel=%d, is_record=%s) ===",
                ch, active_is_record_.load() ? "true" : "false");
    for (const auto &cfg : streams) {
        bool has_appsrc = false;
        {
            std::lock_guard<std::mutex> lk(cfg->appsrc_mutex);
            has_appsrc = (cfg->appsrc != nullptr);
        }
        const bool is_active = (cfg->channel_id == ch);
        RCLCPP_INFO(this->get_logger(),
            "[%s] ch=%d mount=%s topic=%s | active=%s appsrc=%s caps=%s | "
            "topic_frames=%lu skip_ch=%lu skip_no_client=%lu skip_throttle=%lu "
            "skip_caps=%lu skip_buf=%lu push_ok=%lu push_fail=%lu last_flow=%d prime_left=%d",
            cfg->name.c_str(), cfg->channel_id, cfg->mountpoint.c_str(), cfg->topic.c_str(),
            is_active ? "yes" : "no",
            has_appsrc ? "yes" : "no",
            cfg->caps_set.load() ? "yes" : "no",
            cfg->diag_frames_on_topic.load(),
            cfg->diag_skip_wrong_channel.load(),
            cfg->diag_skip_no_appsrc.load(),
            cfg->diag_skip_throttle.load(),
            cfg->diag_skip_caps_fail.load(),
            cfg->diag_skip_buf_fail.load(),
            cfg->diag_push_ok.load(),
            cfg->diag_push_fail.load(),
            cfg->diag_last_push_flow.load(),
            cfg->prime_frames_left.load());
    }
}

void Image2rtsp::setup_topic_stream(shared_ptr<StreamConfig> config) {
    bool use_sensor_qos = this->get_parameter("use_sensor_qos").as_bool();
    rclcpp::QoS qos = use_sensor_qos
        ? rclcpp::QoS(rclcpp::SensorDataQoS().keep_last(config->qos_depth))
        : rclcpp::QoS(rclcpp::KeepLast(config->qos_depth));

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = config->callback_group_;

    if (!config->compressed) {
        config->subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            config->topic, qos,
            [this, config](const sensor_msgs::msg::Image::SharedPtr msg) {
                this->topic_callback(msg, config);
            },
            sub_opts);
        RCLCPP_INFO(this->get_logger(), "Stream '%s': subscribed to '%s'",
                    config->name.c_str(), config->topic.c_str());
    } else {
        config->subscription_compressed_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            config->topic, qos,
            [this, config](const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
                this->compressed_topic_callback(msg, config);
            },
            sub_opts);
        RCLCPP_INFO(this->get_logger(), "Stream '%s': subscribed to compressed '%s'",
                    config->name.c_str(), config->topic.c_str());
    }
}

void Image2rtsp::setup_camera_stream(shared_ptr<StreamConfig> config) {
    RCLCPP_INFO(this->get_logger(), "Stream '%s': camera '%s' %dx%d@%dfps",
                config->name.c_str(), config->device.c_str(),
                config->width, config->height, config->framerate);
}

string Image2rtsp::replace_pipeline_placeholders(const string& pipeline_template, shared_ptr<StreamConfig> config) {
    string pipeline = pipeline_template;
    size_t pos = 0;

    while ((pos = pipeline.find("{DEVICE}", pos)) != string::npos) {
        pipeline.replace(pos, 8, config->device);
        pos += config->device.length();
    }
    pos = 0;
    while ((pos = pipeline.find("{WIDTH}", pos)) != string::npos) {
        pipeline.replace(pos, 7, std::to_string(config->width));
        pos += std::to_string(config->width).length();
    }
    pos = 0;
    while ((pos = pipeline.find("{HEIGHT}", pos)) != string::npos) {
        pipeline.replace(pos, 8, std::to_string(config->height));
        pos += std::to_string(config->height).length();
    }
    pos = 0;
    while ((pos = pipeline.find("{FRAMERATE}", pos)) != string::npos) {
        pipeline.replace(pos, 11, std::to_string(config->framerate));
        pos += std::to_string(config->framerate).length();
    }
    pos = 0;
    while ((pos = pipeline.find("{BITRATE}", pos)) != string::npos) {
        pipeline.replace(pos, 9, std::to_string(config->bitrate));
        pos += std::to_string(config->bitrate).length();
    }

    return pipeline;
}

uint Image2rtsp::extract_framerate(const std::string& pipeline, uint default_framerate) {
    std::string search_str = "framerate=";
    size_t pos = pipeline.find(search_str);
    if (pos == std::string::npos) {
        return default_framerate;
    }
    pos += search_str.length();
    size_t end_pos = pipeline.find_first_of("/,", pos);
    if (end_pos == std::string::npos) {
        return default_framerate;
    }
    try {
        uint framerate = std::stoi(pipeline.substr(pos, end_pos - pos));
        return framerate > 0 ? framerate : default_framerate;
    } catch (const std::exception&) {
        return default_framerate;
    }
}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Image2rtsp>();

    size_t thread_num = std::max<size_t>(2, std::thread::hardware_concurrency() / 2);
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), thread_num);
    exec.add_node(node);
    exec.spin();

    rclcpp::shutdown();
    return 0;
}
