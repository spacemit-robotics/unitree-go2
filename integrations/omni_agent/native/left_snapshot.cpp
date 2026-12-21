// Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0

// A single frame from the navigation camera, on demand.
// Does not open a camera, start VIO, encode RTSP, or touch locomotion.
// Only import the next left MPP buffer when a snapshot has been requested;
// the Trigger response carries the JSON that camera/snapshot.py (parse_reply) reads.
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>
#include <jpeglib.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
extern "C" {
#include "sys_api.h"
#include "vb_api.h"
}
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <mpp_msgs/msg/mpp_video_frame_desc.hpp>
#include <nlohmann/json.hpp>

using Clock = std::chrono::steady_clock;
using json = nlohmann::json;
using Frame = mpp_msgs::msg::MppVideoFrameDesc;
static int64_t clock_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
static std::string base64(const unsigned char* data, size_t n) {
    const char* table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((n + 2) / 3 * 4);
    for (size_t i = 0; i < n; i += 3) {
        const unsigned value = (unsigned(data[i]) << 16) | (i + 1 < n ? unsigned(data[i + 1]) << 8 : 0) |
            (i + 2 < n ? unsigned(data[i + 2]) : 0);
        out += table[value >> 18];
        out += table[(value >> 12) & 63];
        out += i + 1 < n ? table[(value >> 6) & 63] : '=';
        out += i + 2 < n ? table[value & 63] : '=';
    }
    return out;
}
struct Import {
    UL handle = 0;
    S32 fd = -1;
    void* data = nullptr;
    bool synced = false;
    explicit Import(uint64_t token) {
        if (!token || VB_Import(token, &handle) != 0 || !handle) throw std::runtime_error("import_failed");
        if (VB_GetVirAddr(handle, &data) != 0 || !data || VB_GetDmaBufFd(handle, &fd) != 0 || fd < 0) {
            VB_ReleaseBuffer(handle);
            handle = 0;
            throw std::runtime_error("buffer_map_failed");
        }
        dma_buf_sync sync{DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ};
        if (ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync)) {
            VB_ReleaseBuffer(handle);
            handle = 0;
            throw std::runtime_error("read_sync_failed");
        }
        synced = true;
    }
    ~Import() {
        if (synced) {
            dma_buf_sync sync{DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ};
            ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
        }
        if (handle) VB_ReleaseBuffer(handle);
    }
};
struct Jpeg {
    jpeg_compress_struct state{};
    jpeg_error_mgr error{};
    unsigned char* output = nullptr;
    unsigned long bytes = 0;
    Jpeg() {
        state.err = jpeg_std_error(&error);
        error.error_exit = [](j_common_ptr) { throw std::runtime_error("jpeg_failed"); };
        jpeg_create_compress(&state);
        jpeg_mem_dest(&state, &output, &bytes);
    }
    ~Jpeg() {
        jpeg_destroy_compress(&state);
        std::free(output);
    }
};

static std::string encode(const Frame& f, int quality) {
    if (!f.width || !f.height || f.width > 1920 || f.height > 1200 || (f.width & 1) || (f.height & 1) ||
        f.plane_num != 2 || f.pixel_format != MPP_PIXEL_FORMAT_NV12 || f.plane_stride[0] < f.width ||
        f.plane_stride[1] < f.width || f.plane_size[0] < uint64_t(f.plane_stride[0]) * f.height ||
        f.plane_size[1] < uint64_t(f.plane_stride[1]) * (f.height / 2) ||
        uint64_t(f.plane_size[0]) + f.plane_size[1] > f.total_size)
        throw std::runtime_error("invalid_nv12_layout");
    Import buffer(f.token);
    const auto* y = static_cast<uint8_t*>(buffer.data);
    const auto* uv = y + f.plane_size[0];
    Jpeg jpeg;
    jpeg.state.image_width = f.width;
    jpeg.state.image_height = f.height;
    jpeg.state.input_components = 3;
    jpeg.state.in_color_space = JCS_RGB;
    jpeg_set_defaults(&jpeg.state);
    jpeg_set_quality(&jpeg.state, quality, TRUE);
    jpeg_start_compress(&jpeg.state, TRUE);
    std::vector<uint8_t> row(f.width * 3);
    while (jpeg.state.next_scanline < f.height) {
        const auto r = jpeg.state.next_scanline;
        for (unsigned x = 0; x < f.width; ++x) {
            const int c = std::max(0, int(y[r * f.plane_stride[0] + x]) - 16);
            const int d = int(uv[(r / 2) * f.plane_stride[1] + (x & ~1U)]) - 128;
            const int e = int(uv[(r / 2) * f.plane_stride[1] + (x & ~1U) + 1]) - 128;
            row[3 * x] = std::clamp((298 * c + 409 * e + 128) >> 8, 0, 255);
            row[3 * x + 1] = std::clamp((298 * c - 100 * d - 208 * e + 128) >> 8, 0, 255);
            row[3 * x + 2] = std::clamp((298 * c + 516 * d + 128) >> 8, 0, 255);
        }
        JSAMPROW rows[] = {row.data()};
        jpeg_write_scanlines(&jpeg.state, rows, 1);
    }
    jpeg_finish_compress(&jpeg.state);
    if (jpeg.bytes > 1024 * 1024) throw std::runtime_error("jpeg_too_large");
    return base64(jpeg.output, jpeg.bytes);
}

class Snapshots : public rclcpp::Node {
public:
    Snapshots() : Node("go2_left_snapshot") {
        const auto input = declare_parameter<std::string>("input_topic", "/camera/left/frame_desc");
        const auto service = declare_parameter<std::string>("service", "/go2_runtime/camera/snapshot");
        quality_ = declare_parameter<int>("jpeg_quality", 85);
        if (quality_ < 20 || quality_ > 95) throw std::runtime_error("invalid_jpeg_quality");
        epoch_ = std::to_string(getpid()) + "-" + std::to_string(clock_ns());
        group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions options;
        options.callback_group = group_;
        sub_ = create_subscription<Frame>(
            input, rclcpp::SensorDataQoS().keep_last(1), [this](Frame::ConstSharedPtr f) { frame(*f); }, options);
        service_ = create_service<std_srvs::srv::Trigger>(service,
            [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr response) {
                RCLCPP_INFO(get_logger(), "snapshot request received");
                std::unique_lock<std::mutex> lock(mutex_);
                ready_ = false;
                wanted_ = true;
                result_ = json();
                cv_.wait_for(lock, std::chrono::milliseconds(650), [this] { return ready_; });
                wanted_ = false;
                response->success = ready_ && result_.contains("frames");
                if (response->success) result_["sampled_at"]["time_ns"] = clock_ns();
                response->message = ready_ ? result_.dump() : R"({"error":"camera_frame_timeout"})";
                RCLCPP_INFO(
                    get_logger(), "snapshot finished: ok=%d bytes=%zu", response->success, response->message.size());
            });
    }

private:
    void frame(const Frame& f) {
        const auto received = clock_ns();
        const auto source_stamp = int64_t(f.header.stamp.sec) * 1000000000LL + f.header.stamp.nanosec;
        // Frozen source descriptors are never made fresh by callback arrival.
        if (source_stamp <= last_stamp_) return;
        last_stamp_ = source_stamp;
        std::unique_lock<std::mutex> lock(mutex_);
        if (!wanted_) return;
        wanted_ = false;
        RCLCPP_INFO(get_logger(), "capturing source frame %lu", static_cast<unsigned long>(f.frame_index));
        try {
            const auto stamp = json{{"time_ns", received}, {"clock_id", "host_monotonic_receive"}, {"epoch", epoch_}};
            auto image = json{{"image_id", epoch_ + "-" + std::to_string(f.frame_index)}, {"view_id", "front"},
                {"captured_at", stamp}, {"mime_type", "image/jpeg"}, {"width", f.width}, {"height", f.height},
                {"data_base64", encode(f, quality_)}};
            result_ = json{{"source",
                                {{"source_id", "vio_left_camera"}, {"source_type", "physical_camera"},
                                    {"independent_group", "left_uvc"}}},
                {"sampled_at", stamp}, {"frames", json::array({image})},
                {"context",
                    {{"physical_eye", "left"}, {"body_direction", "front"}, {"source_timestamp_ns", source_stamp},
                        {"source_frame_index", f.frame_index}, {"source_frame_id", f.header.frame_id},
                        {"capture_clock_semantics",
                            "host receipt of new source frame; exposure-to-receipt latency not calibrated"},
                        {"metric_projection_available", false}, {"rtsp_enabled", false}}}};
        } catch (const std::exception& error) {
            result_ = json{{"error", error.what()}};
        }
        ready_ = true;
        lock.unlock();
        cv_.notify_one();
    }
    std::mutex mutex_;
    std::condition_variable cv_;
    bool wanted_ = false, ready_ = false;
    int quality_;
    int64_t last_stamp_ = -1;
    std::string epoch_;
    json result_;
    rclcpp::CallbackGroup::SharedPtr group_;
    rclcpp::Subscription<Frame>::SharedPtr sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
};
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    if (SYS_Init() != 0) {
        std::fprintf(stderr, "left_snapshot: MPP SYS_Init failed. Check that the camera publisher and "
            "left_snapshot use compatible MPP libraries and share the same /dev/shm.\n");
        rclcpp::shutdown();
        return 1;
    }
    if (VB_Init() != 0) {
        std::fprintf(stderr, "left_snapshot: MPP VB_Init failed\n");
        SYS_Exit();
        rclcpp::shutdown();
        return 1;
    }
    int code = 0;
    try {
        auto node = std::make_shared<Snapshots>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        code = 1;
    }
    rclcpp::shutdown();
    if (VB_Exit() != 0) {
        std::fprintf(stderr, "left_snapshot: MPP VB_Exit failed\n");
        code = 1;
    }
    if (SYS_Exit() != 0) {
        std::fprintf(stderr, "left_snapshot: MPP SYS_Exit failed\n");
        code = 1;
    }
    return code;
}
