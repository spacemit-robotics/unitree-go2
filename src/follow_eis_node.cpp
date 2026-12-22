// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <mpp_msgs/msg/mpp_video_frame_desc.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include "follow_eis.hpp"
#include <sys_api.h>
#include <vb_api.h>

namespace go2::preview {
namespace {
using Frame = mpp_msgs::msg::MppVideoFrameDesc;
using Info = sensor_msgs::msg::CameraInfo;
using Text = std_msgs::msg::String;
using Flag = std_msgs::msg::Bool;
using Imu = sensor_msgs::msg::Imu;
using Clock = std::chrono::steady_clock;

struct Buffer {
    UL id{};
    ~Buffer() {
        if (id) VB_ReleaseBuffer(id);
    }
    int fd() const {
        int result = -1;
        if (!id || VB_GetDmaBufFd(id, &result) != 0 || result < 0) throw std::runtime_error("invalid video buffer");
        return result;
    }
};

class Preview final : public rclcpp::Node {
public:
    Preview() : Node("go2_follow_eis"), motion_(mount(), declare_parameter("imu_hz", 600.0)) {
        const auto qos = rclcpp::SensorDataQoS().keep_last(1);
        output_ = create_publisher<Frame>("/go2/person_follow/preview_frame", qos);
        status_ = create_publisher<Text>("/go2/person_follow/preview_status", 1);
        enabled_ = create_subscription<Flag>("/go2/person_follow/eis", rclcpp::QoS(1).transient_local(),
            [this](Flag::ConstSharedPtr m) { requested_ = m->data; });
        info_ = create_subscription<Info>("/camera/left/camera_info", qos, [this](Info::ConstSharedPtr m) {
            if (lens_ || m->width != 640 || m->height != 400 || m->distortion_model != "equidistant") return;
            try {
                lens_.emplace(m->k[0], m->k[4], m->k[2], m->k[5], m->d);
            } catch (const std::exception& error) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
            }
        });
        shift_ms_ = declare_parameter("imu_shift_ms", 0.0);
        imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions options;
        options.callback_group = imu_group_;
        imu_ = create_subscription<Imu>("/camera/imu/data_raw", rclcpp::SensorDataQoS().keep_last(64),
            [this](Imu::ConstSharedPtr m) {
                const auto& w = m->angular_velocity;
                const auto& a = m->linear_acceleration;
                const std::lock_guard lock(imu_lock_);
                const double ms = rclcpp::Time(m->header.stamp).nanoseconds() * 1e-6 - shift_ms_;
                motion_.push(ms, {w.x, w.y, w.z}, {a.x, a.y, a.z});
            }, options);
        boxes_ = create_subscription<Text>("/go2/person_follow/status", 1,
            [this](Text::ConstSharedPtr m) { overlay(m->data); });
        crop_ = declare_parameter("left_crop_x", -1);
        if (crop_ == 160 || crop_ == 2080) {
            full_ = create_subscription<Frame>("/camera/full/frame_desc", rclcpp::SensorDataQoS().keep_last(4),
                [this](Frame::ConstSharedPtr m) {
                    originals_.push_back(m);
                    if (originals_.size() > 10) originals_.pop_front();
                });
        }
        frames_ = create_subscription<Frame>("/camera/left/frame_desc", qos,
            [this](Frame::ConstSharedPtr m) { enqueue(m); });
        try {
            gpu_.emplace();
            VbPoolCfg cfg{};
            cfg.u32BufCnt = 8;
            cfg.u32BufSize = 640 * 600;
            cfg.eModId = MPP_ID_V2D;
            cfg.eRemapMode = VBUF_REMAP_MODE_NOCACHE;
            pool_ = VB_CreatePool(&cfg);
            if (!pool_) throw std::runtime_error("preview pool creation failed");
        } catch (const std::exception& error) {
            gpu_.reset();
            RCLCPP_WARN(get_logger(), "EIS unavailable, using raw frames: %s", error.what());
        }
    }

    ~Preview() override {
        gpu_.reset();
        for (UL handle : exports_) {
            VB_Unexport(handle);
        }
        if (pool_) VB_DestroyPool(pool_);
    }

private:
    struct Transform {
        int64_t stamp;
        std::optional<Projection> projection;
    };

    Q mount() {
        auto p = declare_parameter("camera_from_imu", std::vector<double>{});
        if (p.size() != 9) throw std::invalid_argument("invalid camera mount");
        Q q(Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(p.data()));
        if (!(q.norm() > .99 && q.norm() < 1.01)) throw std::invalid_argument("invalid camera rotation");
        return q.normalized();
    }

    void overlay(const std::string& text) {
        auto data = nlohmann::json::parse(text, nullptr, false);
        if (!data.is_object() || !data["boxes"].is_array() || !data["stamp_ns"].is_number_integer()) return;
        const int64_t stamp = data.at("stamp_ns");
        if (requested_ && (history_.empty() || stamp > history_.back().stamp)) {
            pending_.emplace_back(stamp, std::move(data));
            if (pending_.size() > 16) pending_.pop_front();
            return;
        }
        publish_overlay(stamp, data);
    }

    void publish_overlay(int64_t stamp, nlohmann::json& data) {
        const auto match = std::find_if(history_.rbegin(), history_.rend(),
            [stamp](const Transform& t) { return t.stamp == stamp; });
        const bool active = !history_.empty() && history_.back().projection.has_value();
        data["eis_active"] = active;
        data["eis_requested"] = requested_;
        auto& boxes = data["boxes"];
        if (match == history_.rend() || match->projection.has_value() != active) {
            boxes.clear();
        } else if (active) {
            try {
                for (auto& item : boxes) {
                    for (auto key : {"box", "roi"}) {
                        item[key] = lens_->box(*match->projection, item.at(key).get<std::array<int, 4>>());
                    }
                }
                boxes.erase(std::remove_if(boxes.begin(), boxes.end(), [](const auto& b) {
                    return b["box"][2] == 0 || b["box"][3] == 0;
                }), boxes.end());
            } catch (const nlohmann::json::exception&) {
                boxes.clear();
            }
        }
        Text result;
        result.data = data.dump();
        status_->publish(result);
    }

    static bool valid(const Frame& f, unsigned width, unsigned height) {
        return f.version == 1 && f.width == width && f.height == height && f.plane_num == 2 &&
            f.pixel_format == MPP_PIXEL_FORMAT_NV12 && f.plane_stride[0] >= width && f.plane_stride[0] <= 4096 &&
            f.plane_stride[0] == f.plane_stride[1] && f.plane_size[0] == f.plane_stride[0] * height &&
            f.plane_size[1] >= f.plane_stride[1] * (height / 2);
    }

    void render(Frame& f, const WarpGrid& grid) {
        if (!valid(f, 640, 400)) throw std::runtime_error("unexpected left NV12 layout");
        // The full VDEC frame is shared with LAS2. Import only the matching
        // exposure, then release it as soon as the GPU finishes reading it.
        Buffer input;
        int crop = -1;
        int stride = f.plane_stride[0];
        for (const auto& full : originals_) {
            if (full->header.stamp == f.header.stamp && valid(*full, 4000, 1200) &&
                full->token && VB_Import(full->token, &input.id) == 0 && input.id) {
                crop = crop_;
                stride = full->plane_stride[0];
                break;
            }
        }
        if (crop < 0 && (!f.token || VB_Import(f.token, &input.id) != 0 || !input.id))
            throw std::runtime_error("expired camera buffer");
        if (exports_.size() >= 5) {
            VB_Unexport(exports_.front());
            exports_.pop_front();
        }
        Buffer output{VB_GetBuffer(pool_, 0)};
        gpu_->render(input.fd(), output.fd(), stride, crop, grid);

        U64 token{};
        if (VB_Export(output.id, &token) != 0) throw std::runtime_error("preview export failed");
        exports_.push_back(output.id);
        if (crop >= 0) ++full_frames_;
        f.token = token;
        f.pool_id = pool_;
        f.buffer_id = output.id;
        f.align = 1;
        f.total_size = 640 * 600;
        f.plane_stride = {640, 640};
        f.plane_size = {640 * 400, 640 * 200};
        f.plane_size_valid = f.plane_size;
        f.plane_phy_addr = {};
    }

    // Keep descriptors only. The session reserves enough camera exports for
    // the delayed left frames, while inference keeps consuming the live topics.
    void enqueue(const Frame::ConstSharedPtr& next) {
        const int64_t now = rclcpp::Time(next->header.stamp).nanoseconds();
        bool buffer = requested_ && gpu_ && lens_;
        if (buffer && frames_waiting_.empty()) {
            // Raw camera tokens can expire during encoder startup. Start the
            // delay line only when the oldest frame can actually be stabilized.
            const std::lock_guard lock(imu_lock_);
            buffer = motion_.ready(now * 1e-6);
        }
        if (!buffer) {
            frames_waiting_.clear();
            pending_.clear();
            preview(*next);
            return;
        }
        if (!frames_waiting_.empty() && now <= frames_waiting_.back().first) {
            frames_waiting_.clear();
            pending_.clear();
            history_.clear();
        }
        frames_waiting_.emplace_back(now, next);
        // Allow 1 ms timestamp jitter at the sixth frame. The IMU cutoff is
        // checked independently, and a stalled sensor never blocks video.
        const int64_t cutoff = now - static_cast<int64_t>((kLookaheadMs - 1) * 1e6);
        while (frames_waiting_.size() > 8 ||
                (frames_waiting_.size() > 1 && frames_waiting_[1].first <= cutoff))
            frames_waiting_.pop_front();
        if (frames_waiting_.front().first > cutoff) return;
        preview(*frames_waiting_.front().second);
        frames_waiting_.pop_front();
    }

    void preview(const Frame& input) {
        const auto start = Clock::now();
        const auto ns = rclcpp::Time(input.header.stamp).nanoseconds();
        std::optional<Projection> projection;
        Frame frame = input;
        if (requested_ && lens_ && gpu_) {
            try {
                std::vector<eis::Pose> poses;
                const double ms = ns * 1e-6;
                {
                    const std::lock_guard lock(imu_lock_);
                    poses = motion_.window(ms);
                }
                if (!poses.empty()) {
                    history_ms_ = ms - poses.front().time_ms;
                    ahead_ms_ = poses.back().time_ms - ms;
                    WarpGrid grid;
                    const auto applied = lens_->project(poses, ms, grid);
                    render(frame, grid);
                    projection = applied;
                    fov_ = applied.fov;
                    ++warped_;
                }
            } catch (const std::exception& error) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Raw preview: %s", error.what());
            }
        }
        history_.push_back({ns, projection});
        if (history_.size() > 24) history_.pop_front();
        output_->publish(frame);
        while (!pending_.empty() && pending_.front().first <= ns) {
            publish_overlay(pending_.front().first, pending_.front().second);
            pending_.pop_front();
        }
        elapsed_ += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        if (++frames_seen_ == 180) {
            RCLCPP_INFO(get_logger(), "EIS %d/180, %.2f ms/frame, 1920x1200=%d, fov=%.4f, "
                "VQF history_ms=%.1f ahead_ms=%.1f", warped_, elapsed_ / 180, full_frames_, fov_,
                history_ms_, ahead_ms_);
            frames_seen_ = warped_ = full_frames_ = 0;
            elapsed_ = 0;
        }
    }

    Motion motion_;
    double shift_ms_{}, history_ms_{}, ahead_ms_{};
    std::deque<std::pair<int64_t, Frame::ConstSharedPtr>> frames_waiting_;
    std::deque<std::pair<int64_t, nlohmann::json>> pending_;
    std::mutex imu_lock_;
    rclcpp::CallbackGroup::SharedPtr imu_group_;
    std::optional<Lens> lens_;
    std::optional<Warp> gpu_;
    std::deque<UL> exports_;
    std::deque<Transform> history_;
    UL pool_{};
    int frames_seen_{}, warped_{}, full_frames_{}, crop_{};
    double fov_{};
    std::deque<Frame::ConstSharedPtr> originals_;
    rclcpp::Subscription<Frame>::SharedPtr full_;
    double elapsed_{};
    bool requested_{true};
    rclcpp::Subscription<Flag>::SharedPtr enabled_;
    rclcpp::Subscription<Frame>::SharedPtr frames_;
    rclcpp::Subscription<Info>::SharedPtr info_;
    rclcpp::Subscription<Imu>::SharedPtr imu_;
    rclcpp::Subscription<Text>::SharedPtr boxes_;
    rclcpp::Publisher<Frame>::SharedPtr output_;
    rclcpp::Publisher<Text>::SharedPtr status_;
};
}  // namespace
}  // namespace go2::preview

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    if (SYS_Init() != 0) return 1;
    if (VB_Init() != 0) {
        SYS_Exit();
        return 1;
    }
    int result = 0;
    try {
        auto node = std::make_shared<go2::preview::Preview>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("go2_follow_eis"), "%s", error.what());
        result = 1;
    }
    VB_Exit();
    SYS_Exit();
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
