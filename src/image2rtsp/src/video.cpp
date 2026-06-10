#include <gst/gst.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <gst/app/gstappsrc.h>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <sys/stat.h>

#include "../include/image2rtsp.hpp"
#include "../include/image_encodings.h"

using namespace std;

static const char *media_status_str(GstRTSPMediaStatus status){
    switch (status){
        case GST_RTSP_MEDIA_STATUS_UNPREPARED: return "UNPREPARED";
        case GST_RTSP_MEDIA_STATUS_UNPREPARING: return "UNPREPARING";
        case GST_RTSP_MEDIA_STATUS_PREPARING: return "PREPARING";
        case GST_RTSP_MEDIA_STATUS_PREPARED: return "PREPARED";
        case GST_RTSP_MEDIA_STATUS_SUSPENDED: return "SUSPENDED";
        case GST_RTSP_MEDIA_STATUS_ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}

static const char *gst_state_str(GstState state){
    switch (state){
        case GST_STATE_VOID_PENDING: return "VOID_PENDING";
        case GST_STATE_NULL: return "NULL";
        case GST_STATE_READY: return "READY";
        case GST_STATE_PAUSED: return "PAUSED";
        case GST_STATE_PLAYING: return "PLAYING";
        default: return "UNKNOWN";
    }
}

static rclcpp::Logger stream_logger(StreamConfig *config){
    if (config && config->owner){
        return config->owner->get_logger();
    }
    return rclcpp::get_logger("image2rtsp");
}

static void log_pipeline_state(StreamConfig *config, const char *tag, GstElement *pipeline){
    if (!config || !pipeline) return;
    GstState state = GST_STATE_NULL;
    GstState pending = GST_STATE_VOID_PENDING;
    gst_element_get_state(pipeline, &state, &pending, 0);
    RCLCPP_INFO(stream_logger(config),
                "[%s] %s: pipeline state=%s pending=%s prepared=%s",
                config->name.c_str(), tag,
                gst_state_str(state), gst_state_str(pending),
                "n/a");
}

static void reset_stream_diag(StreamConfig *config){
    if (!config) return;
    config->diag_frames_on_topic.store(0);
    config->diag_skip_wrong_channel.store(0);
    config->diag_skip_no_appsrc.store(0);
    config->diag_skip_throttle.store(0);
    config->diag_skip_caps_fail.store(0);
    config->diag_skip_buf_fail.store(0);
    config->diag_push_ok.store(0);
    config->diag_push_fail.store(0);
    config->diag_last_push_flow.store(-999);
}

static void *mainloop(void *arg){
    (void)arg;
    GMainLoop *loop = g_main_loop_new(NULL, FALSE);
    g_main_loop_run(loop);
    g_main_loop_unref(loop);
    return NULL;
}

void Image2rtsp::video_mainloop_start(){
    pthread_t tloop;
    gst_init(NULL, NULL);
    pthread_create(&tloop, NULL, &mainloop, NULL);
}

GstRTSPServer *Image2rtsp::rtsp_server_create(const std::string &port, const bool local_only){
    GstRTSPServer *server = gst_rtsp_server_new();
    g_object_set(server, "service", port.c_str(), NULL);
    if (local_only){
        g_object_set(server, "address", "127.0.0.1", NULL);
    }
    gst_rtsp_server_attach(server, NULL);

    // 定时清理失效 RTSP session
    g_timeout_add_seconds(2, (GSourceFunc)session_cleanup, this);

    return server;
}

void Image2rtsp::rtsp_server_add_url(const char *url, const char *sPipeline, StreamConfig *config){
    GstRTSPMountPoints *mounts;
    GstRTSPMediaFactory *factory;

    mounts = gst_rtsp_server_get_mount_points(rtsp_server);

    factory = gst_rtsp_media_factory_new();
    gst_rtsp_media_factory_set_launch(factory, sPipeline);

    g_signal_connect(factory, "media-configure", (GCallback)media_configure, config);

    // shared=TRUE: 多客户端共用一条编码管道, 避免重复编码占满 GPU
    gst_rtsp_media_factory_set_shared(factory, TRUE);
    // appsrc 直播: 禁止无客户端时挂起 pipeline, 否则与推流互相等待
    gst_rtsp_media_factory_set_suspend_mode(factory, GST_RTSP_SUSPEND_MODE_NONE);
    gst_rtsp_media_factory_set_latency(factory, 100);

    gst_rtsp_mount_points_add_factory(mounts, url, factory);

    g_object_unref(mounts);
}

// 首帧成功 push 后向 x264enc 请求 IDR, 此时编码器已有输入, 比 prepared 时空发更安全
static void force_encoder_keyframe(StreamConfig *config, GstAppSrc *appsrc){
    if (!appsrc) {
        RCLCPP_WARN(stream_logger(config), "[%s] ForceKeyUnit: appsrc is null",
                    config ? config->name.c_str() : "?");
        return;
    }

    GstElement *parent = GST_ELEMENT(gst_element_get_parent(GST_ELEMENT(appsrc)));
    if (!parent) {
        RCLCPP_WARN(stream_logger(config), "[%s] ForceKeyUnit: no parent bin",
                    config->name.c_str());
        return;
    }

    GstElement *venc = gst_bin_get_by_name(GST_BIN(parent), "venc");
    if (!venc){
        RCLCPP_WARN(stream_logger(config), "[%s] ForceKeyUnit: element 'venc' not found",
                    config->name.c_str());
        gst_object_unref(parent);
        return;
    }

    GstPad *sink = gst_element_get_static_pad(venc, "sink");
    if (sink){
        GstStructure *s = gst_structure_new("GstForceKeyUnit",
                                            "all-headers", G_TYPE_BOOLEAN, TRUE,
                                            nullptr);
        const gboolean sent = gst_pad_send_event(sink,
            gst_event_new_custom(GST_EVENT_CUSTOM_DOWNSTREAM, s));
        gst_object_unref(sink);
        RCLCPP_INFO(stream_logger(config),
                    "[%s] ForceKeyUnit on venc: event_sent=%s",
                    config->name.c_str(), sent ? "true" : "false");
    } else {
        RCLCPP_WARN(stream_logger(config), "[%s] ForceKeyUnit: venc sink pad missing",
                    config->name.c_str());
    }
    gst_object_unref(venc);
    gst_object_unref(parent);
}

static void reset_pts_and_throttle(StreamConfig *config){
    if (!config) return;
    std::lock_guard<std::mutex> lk(config->pts_mutex);
    config->pts_base_set = false;
    config->pts_base_gst = 0;
    config->pts_last_gst = 0;
    config->pts_base_ros = rclcpp::Time(0, 0, RCL_ROS_TIME);
    config->throttling_initialized = false;
}

// prepared 可能晚于 configure; 仅作 PTS 复位与补发 IDR, 不能用来门控推流
// (appsrc 直播时 prepare 会等首帧, 若等 prepared 再推流会死锁 -> 20s 超时 UNPREPARED)
static void media_prepared(GstRTSPMedia *media, gpointer user_data){
    (void)media;
    StreamConfig *config = static_cast<StreamConfig *>(user_data);
    if (!config) return;

    reset_pts_and_throttle(config);
    config->prime_frames_left.store(8);
    config->force_keyframe.store(true);

    const GstRTSPMediaStatus media_status = gst_rtsp_media_get_status(media);
    RCLCPP_INFO(stream_logger(config),
                "[%s] RTSP media PREPARED | media_status=%s prime=%d force_keyframe=true",
                config->name.c_str(), media_status_str(media_status),
                config->prime_frames_left.load());
}

// 客户端全部断开 -> RTSP shared factory 销毁 pipeline -> 触发 unprepared
// 必须把 config->appsrc 清空, 否则 ROS 回调会继续往悬空指针上推 buffer
static void media_unprepared(GstRTSPMedia *media, gpointer user_data){
    (void)media;
    StreamConfig *config = static_cast<StreamConfig *>(user_data);
    if (!config) return;

    {
        std::lock_guard<std::mutex> lk(config->appsrc_mutex);
        if (config->appsrc){
            gst_object_unref(config->appsrc);
            config->appsrc = nullptr;
        }
        // 新 pipeline 创建后 caps 必须重新协商
        config->caps_set.store(false);
        config->last_width = 0;
        config->last_height = 0;
        config->last_encoding.clear();
        config->force_keyframe.store(false);
        config->prime_frames_left.store(0);
    }

    // 复位 PTS 基准: 新 pipeline 必须从 0 开始, 否则 rtph264pay 时间戳跳变,
    // 客户端会拒绝/卡死 -> 看似没画面
    {
        std::lock_guard<std::mutex> lk(config->pts_mutex);
        config->pts_base_set = false;
        config->pts_base_gst = 0;
        config->pts_last_gst = 0;
        config->pts_base_ros = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }

    RCLCPP_INFO(stream_logger(config),
                "[%s] RTSP media UNPREPARED | session push_ok=%lu push_fail=%lu last_flow=%d",
                config->name.c_str(),
                config->diag_push_ok.load(),
                config->diag_push_fail.load(),
                config->diag_last_push_flow.load());
}

static void media_configure(GstRTSPMediaFactory *factory, GstRTSPMedia *media, gpointer user_data){
    (void)factory;
    StreamConfig *config = static_cast<StreamConfig *>(user_data);

    if (config){
        // topic / compressed 源: 通过 appsrc 推流
        GstElement *pipeline = gst_rtsp_media_get_element(media);
        GstElement *appsrc_elem = gst_bin_get_by_name(GST_BIN(pipeline), "imagesrc");

        {
            std::lock_guard<std::mutex> lk(config->appsrc_mutex);
            // 旧 appsrc(如果存在) 已经在 unprepared 时清掉, 这里防御性再处理一次
            if (config->appsrc){
                gst_object_unref(config->appsrc);
            }
            config->appsrc = GST_APP_SRC(appsrc_elem);
            // 新 pipeline 必须重新协商 caps
            config->caps_set.store(false);
            config->last_width = 0;
            config->last_height = 0;
            config->last_encoding.clear();
        }

        reset_pts_and_throttle(config);
        reset_stream_diag(config);
        config->force_keyframe.store(true);
        config->prime_frames_left.store(8);

        const int8_t active_ch = config->owner ? config->owner->active_channel() : -1;
        const GstRTSPMediaStatus media_status = gst_rtsp_media_get_status(media);

        if (appsrc_elem){
            gst_util_set_object_arg(G_OBJECT(appsrc_elem), "format", "time");
            g_object_set(G_OBJECT(appsrc_elem),
                         "stream-type", GST_APP_STREAM_TYPE_STREAM,
                         "format", GST_FORMAT_TIME,
                         "is-live", TRUE,
                         "block", FALSE,
                         nullptr);
        }

        // 关键: 客户端断开 -> media unprepared, 必须清掉 appsrc 防悬空
        g_signal_handlers_disconnect_by_func(media, (gpointer)media_unprepared, config);
        g_signal_connect(media, "unprepared", G_CALLBACK(media_unprepared), config);
        g_signal_handlers_disconnect_by_func(media, (gpointer)media_prepared, config);
        g_signal_connect(media, "prepared", G_CALLBACK(media_prepared), config);

        log_pipeline_state(config, "CONFIGURED", pipeline);
        RCLCPP_INFO(stream_logger(config),
                    "[%s] RTSP media CONFIGURED | appsrc=%p media_status=%s active_channel=%d "
                    "this_stream_ch=%d match=%s mount=%s",
                    config->name.c_str(), (void*)appsrc_elem,
                    media_status_str(media_status),
                    active_ch, config->channel_id,
                    (active_ch == config->channel_id) ? "yes" : "no",
                    config->mountpoint.c_str());
        if (!appsrc_elem){
            RCLCPP_ERROR(stream_logger(config),
                         "[%s] CONFIGURED but appsrc 'imagesrc' NOT FOUND in pipeline",
                         config->name.c_str());
        }

        gst_object_unref(pipeline);
    } else {
        // camera 源 (v4l2src 直采), 不走 appsrc, 仅配置组播地址池
        guint i, n_streams;
        n_streams = gst_rtsp_media_n_streams(media);

        for (i = 0; i < n_streams; i++){
            GstRTSPAddressPool *pool;
            GstRTSPStream *stream;
            gchar *min, *max;

            stream = gst_rtsp_media_get_stream(media, i);

            pool = gst_rtsp_address_pool_new();

            min = g_strdup_printf("224.3.0.%d", (2 * i) + 1);
            max = g_strdup_printf("224.3.0.%d", (2 * i) + 2);
            gst_rtsp_address_pool_add_range(pool, min, max, 5000 + (10 * i), 5010 + (10 * i), 1);
            g_free(min);
            g_free(max);
            gst_rtsp_stream_set_address_pool(stream, pool);
            g_object_unref(pool);
        }
    }
}

GstCaps *Image2rtsp::gst_caps_new_from_image(const sensor_msgs::msg::Image::SharedPtr &msg, uint framerate){
    static const std::map<std::string, std::string> known_formats = {
        {sensor_msgs::image_encodings::RGB8, "RGB"},
        {sensor_msgs::image_encodings::RGB16, "RGB16"},
        {sensor_msgs::image_encodings::RGBA8, "RGBA"},
        {sensor_msgs::image_encodings::RGBA16, "RGBA16"},
        {sensor_msgs::image_encodings::BGR8, "BGR"},
        {sensor_msgs::image_encodings::BGR16, "BGR16"},
        {sensor_msgs::image_encodings::BGRA8, "BGRA"},
        {sensor_msgs::image_encodings::BGRA16, "BGRA16"},
        {sensor_msgs::image_encodings::MONO8, "GRAY8"},
        {sensor_msgs::image_encodings::MONO16, "GRAY16_LE"},
        {sensor_msgs::image_encodings::YUV422, "YUY2"},
    };

    if (msg->is_bigendian){
        RCLCPP_ERROR(this->get_logger(), "GST: big endian image format is not supported");
        return nullptr;
    }

    auto format = known_formats.find(msg->encoding);
    if (format == known_formats.end()){
        RCLCPP_ERROR(this->get_logger(), "GST: image format '%s' unknown", msg->encoding.c_str());
        return nullptr;
    }

    return gst_caps_new_simple("video/x-raw",
                               "format", G_TYPE_STRING, format->second.c_str(),
                               "width", G_TYPE_INT, msg->width,
                               "height", G_TYPE_INT, msg->height,
                               "framerate", GST_TYPE_FRACTION, framerate, 1,
                               nullptr);
}

static gboolean session_cleanup(gpointer user_data){
    Image2rtsp *node = static_cast<Image2rtsp *>(user_data);
    if (!node || !node->rtsp_server) return TRUE;

    GstRTSPSessionPool *pool = gst_rtsp_server_get_session_pool(node->rtsp_server);
    int num = gst_rtsp_session_pool_cleanup(pool);
    g_object_unref(pool);

    if (num > 0){
        RCLCPP_INFO(node->get_logger(), "RTSP sessions cleaned: %d", num);
    }
    return TRUE;
}

// PTS 计算: 优先用 ROS stamp 推导(反映真实采集时刻, 编码器 RC 更准),
// 如果 stamp 异常(全 0 或回退), fallback 到本地 steady_clock, 保证 PTS 严格单调递增
GstClockTime Image2rtsp::compute_pts(shared_ptr<StreamConfig> config, const rclcpp::Time& stamp){
    std::lock_guard<std::mutex> lk(config->pts_mutex);

    // stamp 是否有效: 非 0 才认为是真实时间戳
    bool stamp_valid = (stamp.nanoseconds() > 0);

    if (!config->pts_base_set){
        config->pts_base_set = true;
        config->pts_base_gst = 0;
        if (stamp_valid){
            config->pts_base_ros = stamp;
        } else {
            // 用 steady_clock 兜底, 之后 stamp 有效再切回去
            config->pts_base_ros = rclcpp::Time(0, 0, RCL_ROS_TIME);
        }
        config->pts_last_gst = 0;
        config->pts_last_steady = std::chrono::steady_clock::now();
        return 0;
    }

    GstClockTime pts;
    if (config->framerate > 0) {
        // PTS 平滑: 每次推流时 PTS 严格递增固定间隔
        pts = config->pts_last_gst + (GST_SECOND / config->framerate);

        // 如果实际时间漂移过大（比如有大于 2 秒的停顿），则重置基准，防止延迟累积
        if (stamp_valid && config->pts_base_ros.nanoseconds() > 0) {
            auto expected_pts_from_stamp = (stamp - config->pts_base_ros).nanoseconds();
            if (std::abs(static_cast<long long>(pts) - static_cast<long long>(expected_pts_from_stamp)) > 2 * GST_SECOND) {
                config->pts_base_ros = stamp;
                config->pts_base_gst = pts; // 保持当前 pts 递增，防抖动
            }
        } else {
            auto now = std::chrono::steady_clock::now();
            auto expected_pts_from_steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
                now - config->pts_last_steady).count();
            if (expected_pts_from_steady > 2 * GST_SECOND) {
                config->pts_last_steady = now;
            }
        }
    } else {
        if (stamp_valid && config->pts_base_ros.nanoseconds() > 0){
            auto delta_ns = (stamp - config->pts_base_ros).nanoseconds();
            if (delta_ns < 0){
                // stamp 回退: 重新以当前 stamp 为基准, PTS 在上次基础上 +1ms 防回退
                config->pts_base_ros = stamp;
                config->pts_base_gst = config->pts_last_gst + GST_MSECOND;
                pts = config->pts_base_gst;
            } else {
                pts = config->pts_base_gst + static_cast<GstClockTime>(delta_ns);
            }
        } else {
            // 用 steady_clock 算两帧间隔
            auto now = std::chrono::steady_clock::now();
            auto delta_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                now - config->pts_last_steady).count();
            if (delta_ns < 0) delta_ns = 0;
            pts = config->pts_last_gst + static_cast<GstClockTime>(delta_ns);
        }
    }

    config->pts_last_steady = std::chrono::steady_clock::now();

    // 强制单调递增, 防止编码器拒帧
    if (pts <= config->pts_last_gst){
        pts = config->pts_last_gst + GST_MSECOND;
    }
    config->pts_last_gst = pts;
    return pts;
}

bool Image2rtsp::should_drop_frame(shared_ptr<StreamConfig> config, const rclcpp::Time& stamp) {
    if (config->framerate <= 0) return false;
    if (config->prime_frames_left.load() > 0) return false;

    double target_interval = 1.0 / config->framerate;
    bool stamp_valid = (stamp.nanoseconds() > 0);

    std::lock_guard<std::mutex> lk(config->pts_mutex);
    
    if (!config->throttling_initialized) {
        config->throttling_initialized = true;
        if (stamp_valid) {
            config->next_push_ros_time = stamp + rclcpp::Duration(std::chrono::nanoseconds(static_cast<int64_t>(target_interval * 1e9)));
        } else {
            config->next_push_steady_time = std::chrono::steady_clock::now() + std::chrono::nanoseconds(static_cast<long long>(target_interval * 1e9));
        }
        return false;
    }

    if (stamp_valid) {
        // 如果 ROS 消息时间发生大跳跃（例如停止后重启），重置下一次推送时间
        double gap = (stamp - config->next_push_ros_time).seconds();
        if (gap > 2.0 * target_interval || gap < -2.0 * target_interval) {
            config->next_push_ros_time = stamp;
        }
        
        if (stamp < config->next_push_ros_time) {
            return true; // 丢弃
        }
        // 递增期望的下一次推送时间
        config->next_push_ros_time = config->next_push_ros_time + rclcpp::Duration(std::chrono::nanoseconds(static_cast<int64_t>(target_interval * 1e9)));
        // 如果累积落后太多，强制对其当前时间
        if (config->next_push_ros_time < stamp) {
            config->next_push_ros_time = stamp + rclcpp::Duration(std::chrono::nanoseconds(static_cast<int64_t>(target_interval * 1e9)));
        }
    } else {
        auto now = std::chrono::steady_clock::now();
        double gap = std::chrono::duration<double>(now - config->next_push_steady_time).count();
        if (gap > 2.0 * target_interval || gap < -2.0 * target_interval) {
            config->next_push_steady_time = now;
        }
        if (now < config->next_push_steady_time) {
            return true; // 丢弃
        }
        config->next_push_steady_time = config->next_push_steady_time + std::chrono::nanoseconds(static_cast<long long>(target_interval * 1e9));
        if (config->next_push_steady_time < now) {
            config->next_push_steady_time = now + std::chrono::nanoseconds(static_cast<long long>(target_interval * 1e9));
        }
    }
    return false;
}

// 异步保存工作线程
void Image2rtsp::start_save_worker(shared_ptr<StreamConfig> config){
    if (config->save_running.exchange(true)) return;

    config->save_thread = std::thread([this, config](){
        // 确保保存目录存在 (一次性)
        mkdir("/tmp/images", 0755);
        mkdir("/tmp/videos", 0755);

        while (true){
            SaveTask task;
            {
                std::unique_lock<std::mutex> lk(config->save_mutex);
                config->save_cv.wait(lk, [&]{
                    return !config->save_queue.empty() || !config->save_running.load();
                });
                if (!config->save_running.load() && config->save_queue.empty()) {
                    // 停止录制时，关闭 MP4 文件
                    if (config->record_mode == "mp4" && config->mp4_recorder.active()) {
                        const int frames = config->mp4_recorder.frame_count;
                        const std::string path = config->mp4_recorder.filename;
                        config->mp4_recorder.stop();
                        RCLCPP_INFO(this->get_logger(),
                                    "[%s] MP4 recording stopped: %s (%d frames)",
                                    config->name.c_str(), path.c_str(), frames);
                    }
                    return;
                }
                task = std::move(config->save_queue.front());
                config->save_queue.pop_front();
            }
            
            try {
                if (config->record_mode == "mp4") {
                    // MP4 录制模式
                    if (!config->mp4_recorder.is_open()) {
                        // 首次写入，创建 MP4 文件
                        auto now_time_t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
                        std::tm now_tm{};
                        localtime_r(&now_time_t, &now_tm);
                        
                        char time_str[20];
                        snprintf(time_str, sizeof(time_str), "%04d%02d%02d_%02d%02d%02d",
                                 now_tm.tm_year + 1900, now_tm.tm_mon + 1, now_tm.tm_mday,
                                 now_tm.tm_hour, now_tm.tm_min, now_tm.tm_sec);
                        
                        std::string mp4_path = "/tmp/videos/" + config->name + "_" + 
                                               std::string(time_str) + ".mp4";
                        
                        config->mp4_recorder.start(mp4_path, task.image.cols, task.image.rows, 
                                                   config->framerate);
                        
                        RCLCPP_INFO(this->get_logger(),
                                    "[%s] MP4 recording started: %s (%dx%d@%dfps)",
                                    config->name.c_str(), mp4_path.c_str(),
                                    task.image.cols, task.image.rows, config->framerate);
                    }
                    
                    config->mp4_recorder.write_frame(task.image);
                    
                } else {
                    // JPEG 图片序列模式（原有逻辑）
                    if (!cv::imwrite(task.filename, task.image)){
                        RCLCPP_WARN(this->get_logger(),
                                    "[%s] imwrite failed: %s",
                                    config->name.c_str(), task.filename.c_str());
                    }
                }
            } catch (const std::exception& e){
                RCLCPP_WARN(this->get_logger(),
                            "[%s] save exception: %s",
                            config->name.c_str(), e.what());
            }
        }
    });
}

void Image2rtsp::stop_save_worker(shared_ptr<StreamConfig> config){
    if (!config->save_running.exchange(false)) return;
    config->save_cv.notify_all();
    if (config->save_thread.joinable()) config->save_thread.join();
}

void Image2rtsp::enqueue_save(shared_ptr<StreamConfig> config, cv::Mat image, const std::string& filename){
    {
        std::lock_guard<std::mutex> lk(config->save_mutex);
        if (config->save_queue.size() >= StreamConfig::kMaxSaveQueue){
            // 队列满: 丢最老的, 防止内存爆炸
            config->save_queue.pop_front();
        }
        config->save_queue.push_back({std::move(image), filename});
    }
    config->save_cv.notify_one();
}

void Image2rtsp::topic_callback(const sensor_msgs::msg::Image::SharedPtr msg, shared_ptr<StreamConfig> config){
    config->diag_frames_on_topic.fetch_add(1);

    if (active_channel_.load() != config->channel_id) {
        config->diag_skip_wrong_channel.fetch_add(1);
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                             "[%s] skip: wrong channel (active=%d, stream_ch=%d)",
                             config->name.c_str(), active_channel_.load(), config->channel_id);
        return;
    }

    {
        std::lock_guard<std::mutex> lk(config->appsrc_mutex);
        if (config->appsrc == nullptr) {
            config->diag_skip_no_appsrc.fetch_add(1);
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "[%s] skip: no RTSP client / appsrc null (mount=%s)",
                                 config->name.c_str(), config->mountpoint.c_str());
            return;
        }
    }

    if (should_drop_frame(config, rclcpp::Time(msg->header.stamp))) {
        config->diag_skip_throttle.fetch_add(1);
        return;
    }
    // 整段 appsrc 操作走 mutex 保护, 避免与 media_unprepared / media_configure 竞争
    // 而访问已被销毁的 GstAppSrc 元素 (悬空指针 -> flow=-2 / segfault)
    do {
        std::lock_guard<std::mutex> lk(config->appsrc_mutex);
        if (config->appsrc == nullptr){
            break;
        }

        // 1. caps 只在源属性变化时设置一次
        bool need_set_caps = false;
        if (!config->caps_set.load()){
            need_set_caps = true;
        } else if (msg->width != config->last_width
                || msg->height != config->last_height
                || msg->encoding != config->last_encoding){
            RCLCPP_WARN(this->get_logger(),
                        "[%s] image format changed: %ux%u %s -> %ux%u %s, re-set caps",
                        config->name.c_str(),
                        config->last_width, config->last_height, config->last_encoding.c_str(),
                        msg->width, msg->height, msg->encoding.c_str());
            need_set_caps = true;
        }

        if (need_set_caps){
            GstCaps *caps = gst_caps_new_from_image(msg, config->framerate);
            if (!caps){
                config->diag_skip_caps_fail.fetch_add(1);
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                      "[%s] skip: caps negotiation failed (encoding=%s)",
                                      config->name.c_str(), msg->encoding.c_str());
                break;
            }
            gst_app_src_set_caps(config->appsrc, caps);
            RCLCPP_INFO(this->get_logger(),
                        "[%s] appsrc caps set: %ux%u %s @ %u fps",
                        config->name.c_str(), msg->width, msg->height,
                        msg->encoding.c_str(), config->framerate);
            gst_caps_unref(caps);
            config->last_width = msg->width;
            config->last_height = msg->height;
            config->last_encoding = msg->encoding;
            config->caps_set.store(true);
        }

        // 2. 零拷贝: gst_buffer_new_wrapped_full 包裹 ROS msg 数据,
        //    destroy notify 持有 SharedPtr 引用直到 buffer 被释放
        auto *holder = new sensor_msgs::msg::Image::SharedPtr(msg);
        GstBuffer *buf = gst_buffer_new_wrapped_full(
            GST_MEMORY_FLAG_READONLY,
            const_cast<uint8_t *>(msg->data.data()),
            msg->data.size(),
            0,
            msg->data.size(),
            holder,
            [](gpointer p){
                delete static_cast<sensor_msgs::msg::Image::SharedPtr *>(p);
            }
        );
        if (!buf){
            delete holder;
            config->diag_skip_buf_fail.fetch_add(1);
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                  "[%s] skip: gst_buffer_new_wrapped_full failed",
                                  config->name.c_str());
            break;
        }

        // 3. PTS 来自 msg.header.stamp, 不依赖 wall clock
        GstClockTime pts = compute_pts(config, rclcpp::Time(msg->header.stamp));
        GST_BUFFER_PTS(buf) = pts;
        GST_BUFFER_DTS(buf) = pts;
        if (config->framerate > 0){
            GST_BUFFER_DURATION(buf) = GST_SECOND / config->framerate;
        }
        GST_BUFFER_FLAG_SET(buf, GST_BUFFER_FLAG_LIVE);

        // 4. push (push_buffer 即使失败也会消费引用, 不要再 unref)
        GstFlowReturn ret = gst_app_src_push_buffer(config->appsrc, buf);
        config->diag_last_push_flow.store(static_cast<int>(ret));
        if (ret != GST_FLOW_OK){
            config->diag_push_fail.fetch_add(1);
            RCLCPP_WARN(this->get_logger(),
                        "[%s] appsrc push_buffer FAILED flow=%d (%s) pts=%lu size=%zu",
                        config->name.c_str(), (int)ret,
                        ret == GST_FLOW_FLUSHING ? "FLUSHING" :
                        ret == GST_FLOW_EOS ? "EOS" :
                        ret == GST_FLOW_NOT_NEGOTIATED ? "NOT_NEGOTIATED" : "OTHER",
                        (unsigned long)pts, msg->data.size());
        } else {
            config->diag_push_ok.fetch_add(1);
            const uint64_t n = config->diag_push_ok.load();
            if (n == 1 || (n % 100 == 0)) {
                RCLCPP_INFO(this->get_logger(),
                            "[%s] appsrc push OK #%lu pts=%lu %ux%u %s",
                            config->name.c_str(), n, (unsigned long)pts,
                            msg->width, msg->height, msg->encoding.c_str());
            }
            if (config->force_keyframe.exchange(false)){
                force_encoder_keyframe(config.get(), config->appsrc);
            }
            int left = config->prime_frames_left.load();
            if (left > 0){
                config->prime_frames_left.store(left - 1);
            }
        }
    } while (0);

    // 保存：仅当前活动 channel 且 is_record=true
    if (active_is_record_.load()) {
        if (!config->save_running.load()) {
            start_save_worker(config);
        }
        try {
            cv::Mat cv_image;
            if (msg->encoding == "bgr8"){
                cv_image = cv::Mat(msg->height, msg->width, CV_8UC3,
                                   (void *)msg->data.data(), msg->step).clone();
            } else if (msg->encoding == "rgb8"){
                cv::Mat tmp(msg->height, msg->width, CV_8UC3,
                            (void *)msg->data.data(), msg->step);
                cv::cvtColor(tmp, cv_image, cv::COLOR_RGB2BGR);
            } else if (msg->encoding == "mono8"){
                cv_image = cv::Mat(msg->height, msg->width, CV_8UC1,
                                   (void *)msg->data.data(), msg->step).clone();
            } else {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                     "[%s] save unsupported encoding: %s",
                                     config->name.c_str(), msg->encoding.c_str());
                return;
            }

            auto now_time_t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
            auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()) % 1000;
            std::tm now_tm{};
            localtime_r(&now_time_t, &now_tm);

            char sys_time_str[24];
            snprintf(sys_time_str, sizeof(sys_time_str), "%02d%02d%02d%02d%02d%02d%03ld",
                     now_tm.tm_year % 100, now_tm.tm_mon + 1, now_tm.tm_mday,
                     now_tm.tm_hour, now_tm.tm_min, now_tm.tm_sec, (long)now_ms.count());

            std::string filename = "/tmp/images/" + config->name + "_" + std::string(sys_time_str) + ".jpg";
            enqueue_save(config, std::move(cv_image), filename);
        } catch (const std::exception& e){
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "[%s] save prepare exception: %s",
                                 config->name.c_str(), e.what());
        }
    } else if (config->save_running.load()) {
        stop_save_worker(config);
    }
}

void Image2rtsp::compressed_topic_callback(const sensor_msgs::msg::CompressedImage::SharedPtr msg, shared_ptr<StreamConfig> config){
    if (active_channel_.load() != config->channel_id) {
        return;
    }

    {
        std::lock_guard<std::mutex> lk(config->appsrc_mutex);
        if (config->appsrc == nullptr) {
            return;
        }
    }

    if (should_drop_frame(config, rclcpp::Time(msg->header.stamp))) {
        return;
    }
    cv::Mat img = cv::imdecode(cv::Mat(msg->data), cv::IMREAD_UNCHANGED);
    if (img.empty()){
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "[%s] failed to decompress image", config->name.c_str());
        return;
    }

    std::string fmt;
    switch (img.type()){
        case CV_8UC3: fmt = "BGR"; break;
        case CV_8UC4: fmt = "BGRA"; break;
        case CV_8UC1: fmt = "GRAY8"; break;
        default:
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "[%s] compressed: unsupported image type", config->name.c_str());
            return;
    }

    {
        std::lock_guard<std::mutex> lk(config->appsrc_mutex);
        if (config->appsrc != nullptr) {
            bool need_set_caps = !config->caps_set.load()
                || (uint32_t)img.cols != config->last_width
                || (uint32_t)img.rows != config->last_height
                || fmt != config->last_encoding;

            if (need_set_caps){
                GstCaps *caps = gst_caps_new_simple("video/x-raw",
                    "format", G_TYPE_STRING, fmt.c_str(),
                    "width", G_TYPE_INT, img.cols,
                    "height", G_TYPE_INT, img.rows,
                    "framerate", GST_TYPE_FRACTION, config->framerate, 1,
                    nullptr);
                gst_app_src_set_caps(config->appsrc, caps);
                RCLCPP_INFO(this->get_logger(),
                            "[%s] appsrc caps set: %dx%d %s @ %u fps (compressed)",
                            config->name.c_str(), img.cols, img.rows, fmt.c_str(), config->framerate);
                gst_caps_unref(caps);
                config->last_width = img.cols;
                config->last_height = img.rows;
                config->last_encoding = fmt;
                config->caps_set.store(true);
            }

            auto *mat_holder = new cv::Mat(img.clone());
            GstBuffer *buf = gst_buffer_new_wrapped_full(
                GST_MEMORY_FLAG_READONLY,
                mat_holder->data,
                mat_holder->total() * mat_holder->elemSize(),
                0,
                mat_holder->total() * mat_holder->elemSize(),
                mat_holder,
                [](gpointer p){
                    delete static_cast<cv::Mat *>(p);
                }
            );
            if (!buf){
                delete mat_holder;
            } else {
                GstClockTime pts = compute_pts(config, rclcpp::Time(msg->header.stamp));
                GST_BUFFER_PTS(buf) = pts;
                GST_BUFFER_DTS(buf) = pts;
                if (config->framerate > 0){
                    GST_BUFFER_DURATION(buf) = GST_SECOND / config->framerate;
                }
                GST_BUFFER_FLAG_SET(buf, GST_BUFFER_FLAG_LIVE);

                GstFlowReturn ret = gst_app_src_push_buffer(config->appsrc, buf);
                if (ret != GST_FLOW_OK){
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                         "[%s] appsrc push_buffer flow=%d", config->name.c_str(), (int)ret);
                } else {
                    if (config->force_keyframe.exchange(false)){
                        force_encoder_keyframe(config.get(), config->appsrc);
                    }
                    int left = config->prime_frames_left.load();
                    if (left > 0){
                        config->prime_frames_left.store(left - 1);
                    }
                }
            }
        }
    }

    if (active_is_record_.load()) {
        if (!config->save_running.load()) {
            start_save_worker(config);
        }
        try {
            cv::Mat cv_image;
            if (img.type() == CV_8UC3){
                cv_image = img.clone();
            } else if (img.type() == CV_8UC4){
                cv::cvtColor(img, cv_image, cv::COLOR_BGRA2BGR);
            } else if (img.type() == CV_8UC1){
                cv_image = img.clone();
            } else {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                     "[%s] save unsupported compressed image type",
                                     config->name.c_str());
                return;
            }

            auto now_time_t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
            auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()) % 1000;
            std::tm now_tm{};
            localtime_r(&now_time_t, &now_tm);

            char sys_time_str[24];
            snprintf(sys_time_str, sizeof(sys_time_str), "%02d%02d%02d%02d%02d%02d%03ld",
                     now_tm.tm_year % 100, now_tm.tm_mon + 1, now_tm.tm_mday,
                     now_tm.tm_hour, now_tm.tm_min, now_tm.tm_sec, (long)now_ms.count());

            std::string filename = "/tmp/images/" + config->name + "_" + std::string(sys_time_str) + ".jpg";
            enqueue_save(config, std::move(cv_image), filename);
        } catch (const std::exception& e){
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "[%s] save prepare exception: %s",
                                 config->name.c_str(), e.what());
        }
    } else if (config->save_running.load()) {
        stop_save_worker(config);
    }
}
