// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0

// The hardware and replay followers share one entry point. Only the separate
// preview executable links the optional EIS library and GPU backends.
#ifndef GO2_FOLLOW_EIS
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef GO2_PERSON_FOLLOW_SIM
#include <rclcpp/create_timer.hpp>
#include <sensor_msgs/msg/image.hpp>
#else
#include <common/msg/dma_depth_frame_desc.hpp>
#include <mpp_msgs/msg/mpp_video_frame_desc.hpp>
#include <opencv2/calib3d.hpp>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/stat.h>

#include <sys_api.h>
#include <vb_api.h>

// MPP and OpenCV both export a MIN macro.
#undef MIN
#endif

#include "unitree_go2/msg/follow_velocity.hpp"
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

#include "backends/onnx/onnx_infer.h"
#include "follow.hpp"

namespace go2::follow {

// Integrate body yaw between exposures, never through stale or missing IMU data.
// The caller serializes the sensor callback and the short history lookup.
class YawHistory {
public:
    void push(int64_t ns, double rate) {
        if (ns <= 0 || !std::isfinite(rate) || std::abs(rate) > 12.0) return;
        if (!samples_.empty() && ns <= samples_.back().ns) return;
        samples_.push_back({ns, rate});
        while (samples_.size() > 256 || ns - samples_.front().ns > 600000000) {
            samples_.pop_front();
        }
    }

    std::optional<double> between(int64_t start, int64_t end) const {
        if (start >= end || samples_.empty() || start < samples_.front().ns || end > samples_.back().ns)
            return std::nullopt;
        double yaw = 0.0;
        for (size_t i = 1; i < samples_.size(); ++i) {
            const auto& a = samples_[i - 1];
            const auto& b = samples_[i];
            if (b.ns <= start) continue;
            if (b.ns - a.ns > 30000000) return std::nullopt;
            const auto lo = std::max(a.ns, start), hi = std::min(b.ns, end);
            const double mid = 0.5 * ((lo - a.ns) + (hi - a.ns)) / (b.ns - a.ns);
            yaw += (a.rate + mid * (b.rate - a.rate)) * (hi - lo) * 1e-9;
            if (b.ns >= end) return yaw;
        }
        return std::nullopt;
    }

private:
    struct Sample { int64_t ns; double rate; };
    std::deque<Sample> samples_;
};

// Independent constant-velocity Kalman filters for the two box-center angles.
// Prediction is read-only: misses cannot move the last accepted observation.
class BoxMotion {
    struct Axis {
        double angle{}, speed{};
        double p00{0.0016}, p01{}, p11{2.25};

        void update(double observation, double dt, double rotation) {
            constexpr double accel_var = 100.0, noise = 0.0016;
            const double t2 = dt * dt;
            const double a = p00 + 2 * dt * p01 + t2 * p11 + 0.25 * t2 * t2 * accel_var;
            const double b = p01 + dt * p11 + 0.5 * t2 * dt * accel_var;
            const double c = p11 + t2 * accel_var;
            const double prior = angle + speed * dt + rotation;
            const double residual = observation - prior;
            angle = prior + a / (a + noise) * residual;
            speed = std::clamp(speed + b / (a + noise) * residual, -4.0, 4.0);
            p00 = a * noise / (a + noise);
            p01 = b * noise / (a + noise);
            p11 = c - b * b / (a + noise);
        }
    };

public:
    struct Search {
        double dx{}, dy{};
        double factor{4.0};
    };

    void reset(double right, double down) {
        horizontal_ = Axis{right};
        vertical_ = Axis{down};
        compensated_.reset();
    }

    void observe(double right, double down, double dt, std::optional<double> yaw) {
        // Do not reuse image-relative velocity as world-relative velocity.
        if (compensated_ && *compensated_ != yaw.has_value())
            horizontal_ = Axis{right};
        else
            horizontal_.update(right, dt, yaw.value_or(0.0));
        compensated_ = yaw.has_value();
        vertical_.update(down, dt, 0);
    }

    // Only lead a measured target that is moving farther off center.
    // Horizontal speed is right-positive, whereas steering is left-positive.
    double steering_lead(double bearing) const {
        if (!compensated_.value_or(false) || std::abs(bearing) < 0.10 ||
            bearing * horizontal_.speed >= 0.0) return 0.0;
        return std::clamp(-horizontal_.speed * 0.08, -0.12, 0.12);
    }

    Search predict(double right, double down, double fx, double fy, double width, double height,
        double dt, std::optional<double> yaw) const {
        if (dt <= 0 || dt >= 0.30) return {};
        const double horizon = std::min(dt, 0.22);
        const bool compatible = !compensated_ || *compensated_ == yaw.has_value();
        // Positive body yaw turns the lens left, shifting a stationary target right.
        const double x = (compatible ? horizontal_.speed * horizon : 0.0) + yaw.value_or(0.0);
        const double y = vertical_.speed * horizon;
        const auto project = [](double angle, double change, double focal, double limit) {
            const double next = std::clamp(angle + change, -1.35, 1.35);
            return std::clamp(focal * (std::tan(next) - std::tan(angle)), -limit, limit);
        };
        const double dx = project(right, x, fx, std::min(1.5 * width, 96.0));
        const double dy = project(down, y, fy, std::min(0.5 * height, 48.0));
        const double motion = std::hypot(dx / width, dy / height);
        const double gap = std::clamp((dt - 0.115) / 0.10, 0.0, 1.0);
        return {dx, dy, 4.0 + std::min(1.5, motion + gap)};
    }

private:
    Axis horizontal_, vertical_;
    std::optional<bool> compensated_;
};

// J10 is downstream port 2 on the USB20_HOST hub. ttyACM numbering varies across boots.
inline std::string uwb_device() {
    if (access("/dev/go2/uwb", F_OK) == 0) return "/dev/go2/uwb";
    namespace fs = std::filesystem;
    std::error_code ec;
    for (fs::directory_iterator it("/sys/class/tty", ec), end; !ec && it != end; it.increment(ec)) {
        const auto name = it->path().filename().string();
        if (name.find("ttyACM") != 0 && name.find("ttyCH343USB") != 0 && name.find("ttyUSB") != 0) continue;
        std::error_code error;
        auto path = fs::canonical(it->path(), error);
        if (error || path.string().find("/c0a00000.usb2/") == std::string::npos) continue;
        for (; path.has_relative_path(); path = path.parent_path()) {
            std::string vendor, port;
            if (std::ifstream(path / "devpath") >> port && port == "1.2" &&
                std::ifstream(path / "idVendor") >> vendor && vendor == "1a86") return "/dev/" + name;
        }
    }
    return {};
}

// 0x2001 positioning frames only. Consume the newest complete range in centimetres.
// No angular field is decoded. A partial packet can span consecutive reads.
class UwbRange {
public:
    using Time = std::chrono::nanoseconds;
    UwbRange() = default;
    UwbRange(const UwbRange&) = delete;
    UwbRange& operator=(const UwbRange&) = delete;
    ~UwbRange() { stop(); }

    bool start(const std::string& device) {
        stop();
        const int fd = open(device.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) return false;
        if (tcgetattr(fd, &saved_) != 0) {
            close(fd);
            return false;
        }
        fd_ = fd;
        auto raw = saved_;
        cfmakeraw(&raw);
        raw.c_cflag = (raw.c_cflag & ~CRTSCTS) | CLOCAL | CREAD;
        raw.c_cc[VMIN] = 1;
        raw.c_cc[VTIME] = 0;
        cfsetspeed(&raw, B115200);
        if (tcsetattr(fd_, TCSAFLUSH, &raw) == 0) return true;
        stop();
        return false;
    }

    void stop() {
        if (fd_ >= 0) {
            tcsetattr(fd_, TCSANOW, &saved_);
            close(fd_);
            fd_ = -1;
        }
        bytes_.clear();
        meters_.reset();
        polled_.reset();
        received_ = {};
    }

    std::optional<double> read_latest(Time now) {
        if (fd_ < 0) return {};
        if (polled_ && (now < *polled_ || now - *polled_ > kVisionTimeout)) {
            // Never timestamp queued bytes as new after a stalled camera.
            tcflush(fd_, TCIFLUSH);
            bytes_.clear();
            meters_.reset();
        }
        polled_ = now;
        std::array<uint8_t, 1024> chunk;
        for (;;) {
            const auto size = read(fd_, chunk.data(), chunk.size());
            if (size < 0 && (errno == EAGAIN || errno == EINTR)) break;
            if (size <= 0) {
                stop();
                return {};
            }
            bytes_.insert(bytes_.end(), chunk.begin(), chunk.begin() + size);
            parse(now);
        }
        return now - received_ < kVisionTimeout ? meters_ : std::nullopt;
    }

    Time received() const { return received_; }

private:
    void parse(Time now) {
        constexpr std::array<uint8_t, 6> header{0xff, 0xff, 0xff, 0xff, 0, 37};
        constexpr size_t length = 37;
        auto p = bytes_.begin();
        while (bytes_.end() - p >= static_cast<ptrdiff_t>(length)) {
            if (!std::equal(header.begin(), header.end(), p) || p[8] != 0x20 || p[9] != 1) {
                ++p;
                continue;
            }
            uint8_t checksum = 0;
            for (size_t i = 0; i < length; ++i) checksum ^= p[i];
            if (checksum != 0) {
                ++p;
                continue;
            }
            const uint32_t cm = (uint32_t(p[20]) << 24) | (uint32_t(p[21]) << 16) | (uint32_t(p[22]) << 8) | p[23];
            meters_.reset();
            if (cm > 0 && cm < 65535) meters_ = cm * 0.01;
            received_ = now;
            p += length;
        }
        bytes_.erase(bytes_.begin(), p);
    }

    int fd_{-1};
    termios saved_{};
    std::vector<uint8_t> bytes_;
    std::optional<Time> polled_;
    std::optional<double> meters_;
    Time received_{};
};

}  // namespace go2::follow

namespace {

using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;
using TrackingTime = std::chrono::nanoseconds;
constexpr int kWidth = 384;
constexpr int kHeight = 288;
constexpr float kMaxDepth = 6.0F;
constexpr double kUwbForwardOffset = 0.20;  // Antenna ahead of base_link, in meters.
constexpr double kFollowDistance = 1.0;
using go2::follow::kForward;
using go2::follow::kTurnRate;
using go2::follow::kVisionTimeout;
using go2::follow::kCommandPeriod;
static_assert(kCommandPeriod == std::chrono::duration<double>(go2::follow::kCommandPeriodSeconds));
// Bridge short detection gaps only while fresh stereo frames keep arriving.
constexpr auto kDirectHold = 300ms;
constexpr auto kPreviewTimeout = 750ms;
constexpr auto kCameraClockLead = 100ms;
constexpr char kPrefix[] = "/go2/person_follow/";

std::string topic(const char* name) { return std::string(kPrefix) + name; }

struct FrameInfo {
    builtin_interfaces::msg::Time stamp;
    uint32_t index{};
    double fx{}, fy{}, cx{}, cy{};
    std::array<double, 16> left_from_depth{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    bool valid_intrinsics() const {
        return std::isfinite(fx) && fx > 0 && std::isfinite(fy) && fy > 0 && std::isfinite(cx) && std::isfinite(cy) &&
            cx >= 0 && cx < kWidth && cy >= 0 && cy < kHeight;
    }
};

#ifndef GO2_PERSON_FOLLOW_SIM
using Depth = common::msg::DmaDepthFrameDesc;
using Left = mpp_msgs::msg::MppVideoFrameDesc;
using Intrinsics = sensor_msgs::msg::CameraInfo;

class ImportedBuffer {
public:
    explicit ImportedBuffer(uint64_t token) {
        if (VB_Import(token, &handle_) != 0 || !handle_) {
            throw std::runtime_error("MPP import failed");
        }
    }
    ~ImportedBuffer() { VB_ReleaseBuffer(handle_); }
    ImportedBuffer(const ImportedBuffer&) = delete;
    ImportedBuffer& operator=(const ImportedBuffer&) = delete;

    cv::Mat copy(int width, int height, int type, uint32_t stride) const {
        cv::Mat image(height, width, type);
        const size_t row_bytes = image.cols * image.elemSize();
        int fd = -1;
        void* address = nullptr;
        struct stat info{};
        if (VB_GetDmaBufFd(handle_, &fd) != 0 || VB_GetVirAddr(handle_, &address) != 0 || !address ||
            fstat(fd, &info) != 0 || info.st_size <= 0 ||
            uint64_t(height - 1) * stride + row_bytes > static_cast<uint64_t>(info.st_size)) {
            throw std::runtime_error("invalid MPP frame allocation");
        }
        dma_buf_sync sync{DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ};
        if (ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) != 0) {
            throw std::runtime_error("MPP read sync failed");
        }
        for (int row = 0; row < height; ++row) {
            std::memcpy(image.ptr(row), static_cast<const uint8_t*>(address) + row * stride, row_bytes);
        }
        sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
        if (ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) != 0) {
            throw std::runtime_error("MPP read end sync failed");
        }
        return image;
    }

private:
    UL handle_{0};
};
#else
bool valid_image(const sensor_msgs::msg::Image& image, const char* encoding, unsigned pixel_bytes) {
    return image.width == kWidth && image.height == kHeight && image.encoding == encoding &&
        !image.is_bigendian && image.step == kWidth * pixel_bytes &&
        image.data.size() == static_cast<size_t>(image.step) * image.height;
}
#endif

using go2::follow::Person;
using go2::follow::overlap;

cv::Rect sample_rect(const cv::Rect& box) {
    return {box.x + box.width * 35 / 100, box.y + box.height * 20 / 100,
        std::max(1, box.width * 30 / 100), std::max(1, box.height * 30 / 100)};
}

cv::Point2f center(const cv::Rect& r) { return {r.x + r.width * 0.5F, r.y + r.height * 0.5F}; }

std::optional<float> depth_at(const cv::Mat& depth, const cv::Rect& roi) {
    std::vector<float> samples;
    for (int y = roi.y; y < roi.br().y; ++y) {
        const auto* row = depth.ptr<float>(y);
        for (int x = roi.x; x < roi.br().x; ++x) {
            const float z = row[x];
            if (std::isfinite(z) && z >= 0.25F && z <= kMaxDepth) samples.push_back(z);
        }
    }
    if (samples.size() < static_cast<size_t>(std::max(8, roi.area() / 2))) return std::nullopt;
    std::sort(samples.begin(), samples.end());
    const auto n = samples.size();
    const float median = samples[n / 2];
    if (samples[3 * n / 4] - samples[n / 4] > std::max(0.30F, 0.20F * median)) return std::nullopt;
    return median;
}

// Start each lock from the valid detection nearest the image center.
// Require AVTrack and continuity with the last or predicted box.
const Person* select_person(const std::vector<Person>& people, const Person* previous,
    const std::optional<cv::Rect>& tracked, const std::optional<cv::Rect>& predicted, bool range_available) {
    if (previous && !tracked) return nullptr;
    const cv::Point2f aim(kWidth * 0.5F, kHeight * 0.5F);
    const Person* match = nullptr;
    std::pair<float, float> best{};
    for (const auto& person : people) {
        if ((!person.depth && !range_available) || !person.depth_roi) continue;
        // Shared depth pixels cannot reliably be assigned to a particular person.
        const auto sample = *person.depth_roi;
        if (std::any_of(people.begin(), people.end(), [&](const Person& other) {
                return &other != &person && (other.box & sample).area() > 0;
            })) continue;
        const auto offset = center(person.box) - aim;
        auto rank = std::make_pair(offset.dot(offset), person.depth.value_or(INFINITY));
        if (previous) {
            const float affinity = overlap(person.box, *tracked);
            const float continuity = overlap(person.box, previous->box);
            // A fast turn can separate consecutive boxes. Still require a
            // strong tracker match. Only compare successive optical depths.
            const bool recovered = predicted && affinity >= 0.30F && overlap(person.box, *predicted) >= 0.20F;
            if (affinity < 0.10F || (continuity < 0.05F && !recovered) ||
                (person.depth && previous->depth && std::abs(*person.depth - *previous->depth) > 0.65F)) continue;
            rank = {-affinity, -continuity};
        }
        if (!match || rank < best) {
            match = &person;
            best = rank;
        }
    }
    return match;
}

// Undo the actual integer padding and rounding before NMS, depth lookup and tracking.
cv::Rect depth_box(float x0, float y0, float x1, float y1, const cv::Rect& content) {
    const float sx = float(kWidth) / content.width, sy = float(kHeight) / content.height;
    const auto point = [&](float x, float y) {
        return cv::Point(std::clamp(cvRound((x - content.x) * sx), 0, kWidth),
            std::clamp(cvRound((y - content.y) * sy), 0, kHeight));
    };
    return cv::Rect(point(x0, y0), point(x1, y1));
}

onnx_runtime::RuntimeOptions follow_runtime() {
    onnx_runtime::RuntimeOptions config;
#if defined(GO2_PERSON_FOLLOW_SIM) && !defined(__riscv)
    config.provider = "cpu";
#else
    config.provider = "spacemit";
    config.affinity = "10;11";  // LAS2 uses 8 and 9.
#endif
    config.threads = 2;
    config.ort_spinning = false;
    return config;
}

class Detector {
public:
    explicit Detector(const std::string& path) {
        if (!model_.Init(path, follow_runtime())) throw std::runtime_error(model_.GetLastError());
        if (model_.GetInputCount() != 1 || model_.GetOutputCount() != 9 ||
            model_.GetInputInfo(0).shape != std::vector<int64_t>{1, 3, kInputHeight, kInputWidth}) {
            throw std::runtime_error("expected YOLOv8n 640x352 no_dfl with nine outputs");
        }
        for (int level = 0; level < 3; ++level) {
            const int stride = 8 << level;
            for (int i = 0; i < 3; ++i) {
                const std::vector<int64_t> shape{1, kChannels[i], kInputHeight / stride, kInputWidth / stride};
                if (model_.GetOutputInfo(3 * level + i).shape != shape) {
                    throw std::runtime_error("expected YOLOv8n box, class and score sum at each stride");
                }
            }
        }
    }

    std::vector<Person> detect(const cv::Mat& rgb) {
        // Rectified LAS2 RGB is 4:3. Preserve its aspect ratio and leave the padding at 114/255.
        const int width = cvRound(double(kInputHeight) * rgb.cols / rgb.rows);
        const cv::Rect content((kInputWidth - width) / 2, 0, width, kInputHeight);
        cv::resize(rgb, resized_, content.size());
        cv::split(resized_, channels_);
        for (int c = 0; c < 3; ++c) {
            cv::Mat plane(kInputHeight, kInputWidth, CV_32F, pixels_.data() + c * kInputHeight * kInputWidth);
            channels_[c].convertTo(plane(content), CV_32F, 1.0 / 255.0);
        }
        model_.SetInputFromFloat(0, pixels_.data(), pixels_.size());
        if (!model_.Run()) throw std::runtime_error(model_.GetLastError());
        std::vector<Person> proposals;
        for (int level = 0; level < 3; ++level) {
            decode(level, content, proposals);
        }
        std::sort(proposals.begin(), proposals.end(), [](const Person& a, const Person& b) {
            return a.score > b.score;
        });
        std::vector<Person> people;
        for (const auto& candidate : proposals) {
            if (std::none_of(people.begin(), people.end(), [&](const Person& accepted) {
                return overlap(accepted.box, candidate.box) > 0.45F;
            })) {
                people.push_back(candidate);
            }
        }
        return people;
    }

private:
    static constexpr int kInputWidth = 640, kInputHeight = 352;
    static constexpr int kBins = 16;
    static constexpr int kChannels[] = {4 * kBins, 80, 1};
    static constexpr float kConfidence = 0.30F;

    // The no_dfl export leaves 16 logits per side. Decode their softmax expectation in grid cells.
    static float distance(const float* logits, int cells) {
        float peak = logits[0];
        for (int i = 1; i < kBins; ++i) {
            peak = std::max(peak, logits[i * cells]);
        }
        float weighted = 0, total = 0;
        for (int i = 0; i < kBins; ++i) {
            const float weight = std::exp(logits[i * cells] - peak);
            weighted += weight * i;
            total += weight;
        }
        return weighted / total;
    }

    void decode(int level, const cv::Rect& content, std::vector<Person>& proposals) const {
        const int stride = 8 << level;
        const int cols = kInputWidth / stride, cells = cols * (kInputHeight / stride);
        const auto& boxes = model_.GetOutput(3 * level);
        const auto& scores = model_.GetOutput(3 * level + 1);
        const auto& sums = model_.GetOutput(3 * level + 2);
        if (boxes.size() != size_t(kChannels[0] * cells) || scores.size() != size_t(kChannels[1] * cells) ||
            sums.size() != size_t(cells)) throw std::runtime_error("invalid YOLOv8n output size");
        for (int i = 0; i < cells; ++i) {
            // COCO class zero is person. Both score outputs already include the sigmoid.
            const float score = scores[i];
            if (!(sums[i] >= kConfidence && score >= kConfidence && score <= 1.0F)) continue;
            int c = 1;
            while (c < kChannels[1] && scores[c * cells + i] <= score) {
                ++c;
            }
            if (c != kChannels[1]) continue;
            const float x = i % cols + 0.5F, y = i / cols + 0.5F;
            const auto side = [&](int n) { return distance(boxes.data() + n * kBins * cells + i, cells); };
            const float x0 = (x - side(0)) * stride, y0 = (y - side(1)) * stride;
            const float x1 = (x + side(2)) * stride, y1 = (y + side(3)) * stride;
            if (!(x1 > x0 && y1 > y0)) continue;
            const auto box = depth_box(x0, y0, x1, y1, content);
            if (box.width >= 12 && box.height >= 20) proposals.push_back({box, score, {}, {}});
        }
    }

    onnx_runtime::OnnxRuntimeClass model_;
    cv::Mat resized_, channels_[3];
    std::vector<float> pixels_ = std::vector<float>(3 * kInputHeight * kInputWidth, 114.0F / 255.0F);
};

// Keep the template fixed for each lock. Search and decode in the same
// shifted crop, without moving the accepted box on an unconfirmed frame.
class AvTracker {
public:
    explicit AvTracker(const std::string& path) {
        const auto config = follow_runtime();
        if (!model_.Init(path, config)) throw std::runtime_error("AVTrack: " + model_.GetLastError());
        if (model_.GetInputCount() != 2 || model_.GetOutputCount() != 3 ||
            model_.GetInputInfo(0).shape != std::vector<int64_t>{1, 3, 128, 128} ||
            model_.GetInputInfo(1).shape != std::vector<int64_t>{1, 3, 256, 256}) {
            throw std::runtime_error("unexpected AVTrack model inputs");
        }
        const auto& shape = model_.GetOutputInfo(0).shape;
        if (shape.size() != 4 || shape[0] != 1 || shape[1] != 1 || shape[2] <= 0 || shape[3] <= 0 ||
            shape[2] > kSearchSize || shape[3] > kSearchSize ||
            model_.GetOutputInfo(1).shape != std::vector<int64_t>{1, 2, shape[2], shape[3]} ||
            model_.GetOutputInfo(2).shape != model_.GetOutputInfo(1).shape) {
            throw std::runtime_error("unexpected AVTrack model outputs");
        }
        feature_height_ = static_cast<int>(shape[2]);
        feature_width_ = static_cast<int>(shape[3]);
    }

    void initialize(const cv::Mat& rgb, const cv::Rect& box) {
        patch(rgb, box, 2.0F, 128);
        model_.SetInputFromFloat(0, pixels_.data(), pixels_.size());
    }

    std::optional<cv::Rect> track(const cv::Mat& rgb, const cv::Rect& search, float factor) {
        const float side = patch(rgb, search, factor, kSearchSize);
        model_.SetInputFromFloat(1, pixels_.data(), pixels_.size());
        if (!model_.Run()) throw std::runtime_error("AVTrack: " + model_.GetLastError());
        const auto& scores = model_.GetOutput(0);
        const auto& sizes = model_.GetOutput(1);
        const auto& offsets = model_.GetOutput(2);
        const int cells = feature_width_ * feature_height_;
        if (scores.size() != static_cast<size_t>(cells) || sizes.size() != scores.size() * 2 ||
            offsets.size() != sizes.size()) {
            throw std::runtime_error("unexpected AVTrack output sizes");
        }
        const auto peak = std::max_element(scores.begin(), scores.end());
        // Match the low-score gate used in the existing AVTrack video pipeline.
        if (!std::isfinite(*peak) || *peak < 0.05F) return std::nullopt;
        const int i = static_cast<int>(peak - scores.begin());
        const float width = sizes[i] * side;
        const float height = sizes[cells + i] * side;
        const float dx = ((i % feature_width_ + offsets[i]) / feature_width_ - 0.5F) * side;
        const float dy = ((i / feature_width_ + offsets[cells + i]) / feature_height_ - 0.5F) * side;
        if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(width) || !std::isfinite(height) ||
            width < 10.0F || height < 10.0F || std::abs(dx) > side || std::abs(dy) > side ||
            width > side || height > side) {
            return std::nullopt;
        }
        const cv::Rect2f result(crop_center_.x - width * 0.5F + dx,
            crop_center_.y - height * 0.5F + dy, width, height);
        const auto clipped = result & cv::Rect2f(0, 0, rgb.cols, rgb.rows);
        if (clipped.width < 10.0F || clipped.height < 10.0F) return std::nullopt;
        return cv::Rect(clipped);
    }

private:
    float patch(const cv::Mat& rgb, const cv::Rect& box, float factor, int size) {
        const int side = static_cast<int>(std::ceil(std::sqrt(box.area()) * factor));
        const int x = static_cast<int>(std::round(box.x + 0.5F * (box.width - side)));
        const int y = static_cast<int>(std::round(box.y + 0.5F * (box.height - side)));
        crop_center_ = {x + side * 0.5F, y + side * 0.5F};
        const auto valid = cv::Rect(x, y, side, side) & cv::Rect(0, 0, rgb.cols, rgb.rows);
        cv::Mat crop(side, side, CV_8UC3, cv::Scalar(0));
        rgb(valid).copyTo(crop(cv::Rect(valid.x - x, valid.y - y, valid.width, valid.height)));
        cv::resize(crop, crop, cv::Size(size, size));
        constexpr std::array<float, 3> mean{0.485F, 0.456F, 0.406F};
        constexpr std::array<float, 3> stddev{0.229F, 0.224F, 0.225F};
        pixels_.resize(3 * size * size);
        for (int row = 0; row < size; ++row) {
            const auto* src = crop.ptr<cv::Vec3b>(row);
            for (int col = 0; col < size; ++col) {
                for (int channel = 0; channel < 3; ++channel) {
                    pixels_[(channel * size + row) * size + col] =
                        (src[col][channel] / 255.0F - mean[channel]) / stddev[channel];
                }
            }
        }
        return static_cast<float>(side);
    }

    static constexpr int kSearchSize = 256;
    onnx_runtime::OnnxRuntimeClass model_;
    cv::Point2f crop_center_;
    std::vector<float> pixels_;
    int feature_width_{}, feature_height_{};
};

// Body-frame visual servo. Update the filters once per observation,
// then slew the commands on the independent 25 Hz timer.
struct DirectFollow {
    double range{}, bearing{}, forward{}, lateral{}, turn{};
    TrackingTime observed{}, measured{}, tick{};
    bool close_sample{}, retreating{}, using_uwb{};
    double latest_bearing{}, lead{};

    void stop_retreat() {
        close_sample = retreating = false;
        if (forward < 0.0) forward = 0.0;
    }

    void observe(double meters, double radians, TrackingTime now, double steering_lead,
        bool new_range, bool uwb) {
        latest_bearing = radians;
        lead = steering_lead;
        if (observed == TrackingTime{} || now - observed >= kVisionTimeout) {
            bearing = radians;
        } else {
            const double dt = std::chrono::duration<double>(now - observed).count();
            const double alpha = 1.0 - std::exp(-dt / 0.13);
            bearing += alpha * (radians - bearing);
        }
        observed = now;
        // Switch immediately in both directions. Never smooth a radio measurement.
        const bool changed = uwb != using_uwb;
        using_uwb = uwb;
        if (!new_range && !changed) return;
        if (uwb || changed || measured == TrackingTime{} || now - measured >= kVisionTimeout) {
            range = meters;
        } else {
            const double dt = std::chrono::duration<double>(now - measured).count();
            // Bound isolated background-depth spikes but respond promptly to an approaching person.
            range += (1.0 - std::exp(-dt / 0.13)) * std::clamp(meters - range, -1.0, 0.45);
        }
        // Two distinct measurements to enter, a wider release threshold to
        // avoid oscillating around the standoff distance.
        if (now - measured > 180ms || meters >= kFollowDistance - 0.02) stop_retreat();
        const bool close = meters < kFollowDistance - 0.06;
        if (close && close_sample) retreating = true;
        close_sample = close;
        measured = now;
    }

    void command(TrackingTime now, double raw_range) {
        if (observed == TrackingTime{} || now - observed >= kDirectHold) {
            *this = {};
            return;
        }
        const auto interval = tick == TrackingTime{} ? kCommandPeriod : now - tick;
        tick = now;
        const double dt = std::clamp(std::chrono::duration<double>(interval).count(), 0.0, 0.06);
        if (now - measured > 180ms) stop_retreat();
        const double age = std::chrono::duration<double>(now - observed).count();
        const double close = std::clamp((1.65 - raw_range) / 0.50, 0.0, 1.0);
        // Near the camera use the latest bearing and at most 80 ms of lead.
        // Prediction never starts a turn by itself or extends the target hold.
        const double aim = bearing + close * (0.75 * (latest_bearing - bearing) +
            lead * std::clamp(1.0 - age / 0.18, 0.0, 1.0));
        const double offset = std::max(0.0, std::abs(aim) - 0.045);
        const double desired_turn = std::copysign(std::min(kTurnRate, (2.0 + 0.85 * close) * offset), aim);
        const double yaw_step = (3.0 + 2.5 * close) * dt;
        turn += std::clamp((age > 0.18 ? 0.0 : desired_turn) - turn, -yaw_step, yaw_step);
        if (retreating) {
            // Give yaw priority as the measured box approaches the edge.
            const double error = std::max(0.0, kFollowDistance - raw_range);
            const double angle = std::max(std::abs(latest_bearing), std::abs(aim));
            const double scale = std::clamp((0.45 - angle) / 0.30, 0.0, 1.0);
            const double speed = std::min(0.30, 1.8 * error) * scale;
            forward = forward > 0.0 ? 0.0 : std::max(-speed, forward - 0.95 * dt);
            lateral = 0.0;
            return;
        }
        const double alignment = std::clamp((0.85 - std::abs(aim)) / 0.6, 0.0, 1.0);
        const double gap = std::max(0.0, range - kFollowDistance - 0.04);
        double speed = std::min(kForward, 1.25 * gap) * alignment;
        if (range < kFollowDistance + 0.09 && forward < 0.09) speed = 0.0;
        // Coast down after a brief detection gap while keeping the target lock.
        if (age > 0.18) speed = std::min(speed, std::max(0.0, forward - 1.4 * dt));
        const double acceleration = raw_range > 1.6 && range > 1.6 ? 1.45 : 0.9;
        forward += std::clamp(speed - forward, -go2::follow::kBrakingDeceleration * dt, acceleration * dt);
        // Blend in a small side step at close range. Large turns and distant targets use yaw.
        const double near = std::clamp(2.5 - range, 0.0, 1.0);
        const double side_error = std::max(0.0, std::abs(bearing) - 0.09);
        const double side_speed = std::min(0.18, 0.65 * side_error) * near * alignment;
        const double desired_side = age > 0.18 ? 0.0 : std::copysign(side_speed, bearing);
        // Brake to zero before reversing, even if the selected box crosses the image center.
        const double side_target = desired_side * lateral < 0.0 ? 0.0 : desired_side;
        const double side_step = (std::abs(side_target) < std::abs(lateral) ? 0.9 : 0.5) * dt;
        lateral += std::clamp(side_target - lateral, -side_step, side_step);
        if (raw_range <= kFollowDistance) forward = 0.0;
    }
};

class PersonFollow : public rclcpp::Node {
public:

    PersonFollow() : Node("go2_person_follow"),
        detector_(declare_parameter("model_path", std::string{})),
        tracker_(declare_parameter("tracker_model_path", std::string{})) {
        const auto translation = declare_parameter("base_from_left.translation", std::vector<double>{0.28, 0.03, 0.12});
        const auto rotation = declare_parameter("base_from_left.quaternion_xyzw", std::vector<double>{-0.5, 0.5, -0.5, 0.5});
        if (translation.size() != 3 || rotation.size() != 4) throw std::invalid_argument("invalid stereo mount");
        cylinder_offset_ = declare_parameter("navigation_cylinder_offset", 0.18);
        if (!std::isfinite(cylinder_offset_) || cylinder_offset_ <= 0.0 || cylinder_offset_ > 1.0)
            throw std::invalid_argument("invalid navigation cylinder offset");
        base_from_left_.setOrigin(tf2::Vector3(translation[0], translation[1], translation[2]));
        base_from_left_.setRotation(tf2::Quaternion(rotation[0], rotation[1], rotation[2], rotation[3]));

        imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions options;
        options.callback_group = imu_group_;
        gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>("/go2/body_imu",
            rclcpp::SensorDataQoS().keep_last(12), [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
                std::lock_guard guard(gyro_mutex_);
                gyro_.push(rclcpp::Time(msg->header.stamp).nanoseconds(), msg->angular_velocity.z);
            }, options);
        commands_ = create_publisher<unitree_go2::msg::FollowVelocity>(topic("cmd_vel"), rclcpp::SensorDataQoS());
        state_ = create_publisher<std_msgs::msg::String>(topic("status"), 1);
        const auto device = declare_parameter("uwb_device", std::string{});
        uwb_sub_ = create_subscription<std_msgs::msg::Bool>(topic("uwb"), rclcpp::QoS(1).transient_local(),
            [this, device](std_msgs::msg::Bool::ConstSharedPtr request) {
                if (request->data) {
                    if (!uwb_.start(device.empty() ? go2::follow::uwb_device() : device))
                        RCLCPP_WARN(get_logger(), "UWB serial unavailable, continuing with stereo only");
                } else {
                    uwb_.stop();
                    std::lock_guard lock(control_mutex_);
                    if (servo_.using_uwb) {
                        servo_ = {};
                        measurement_stamp_ = builtin_interfaces::msg::Time();
                    }
                }
            });
        mode_sub_ = create_subscription<std_msgs::msg::String>("/go2/status",
            rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr status) {
                const auto data = nlohmann::json::parse(status->data, nullptr, false);
                const bool enabled = data.is_object() && data.contains("person_follow_enabled") &&
                    data["person_follow_enabled"] == true && data.contains("person_follow_start_ns") &&
                    data["person_follow_start_ns"].is_number_integer();
                const auto start = enabled ? data["person_follow_start_ns"].get<int64_t>() : 0;
                std::lock_guard lock(control_mutex_);
                if (start != follow_start_ns_) {
                    reset_target();
                    follow_start_ns_ = start;
                }
                mode_received_at_ = tracking_now();
            });
        command_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
#ifdef GO2_PERSON_FOLLOW_SIM
        sim_depth_sub_ = create_subscription<Image>(topic("sim/depth"), 1, [this](Image::ConstSharedPtr msg) {
            if (fresh(msg->header.stamp) && (!sim_depth_ ||
                rclcpp::Time(msg->header.stamp) > rclcpp::Time(sim_depth_->header.stamp))) sim_depth_ = msg;
        });
        sim_info_sub_ = create_subscription<CameraInfo>(topic("sim/camera_info"), 1,
            [this](CameraInfo::ConstSharedPtr msg) { sim_info_ = msg; });
        sim_rgb_sub_ = create_subscription<Image>(topic("sim/rgb"), 1, [this](Image::ConstSharedPtr msg) {
            if (sim_info_ && sim_depth_) sim_frame(msg, sim_depth_, sim_info_);
        });
        timer_ = rclcpp::create_timer(this, get_clock(), kCommandPeriod,
            [this]() { publish_velocity(); }, command_group_);
#else
        const auto latest = rclcpp::SensorDataQoS().keep_last(1);
        depth_sub_ = create_subscription<Depth>("/las2/depth_desc", latest,
            [this](Depth::ConstSharedPtr msg) { receive_depth(*msg); });
        info_sub_ = create_subscription<Intrinsics>("/camera/left/camera_info", latest,
            [this](Intrinsics::ConstSharedPtr msg) { camera_ = msg; });
        left_sub_ = create_subscription<Left>("/camera/left/frame_desc", latest,
            [this](Left::ConstSharedPtr msg) { receive_left(*msg); });
        timer_ = create_wall_timer(kCommandPeriod, [this]() { publish_velocity(); }, command_group_);
#endif
    }

private:
    TrackingTime tracking_now() {
#ifdef GO2_PERSON_FOLLOW_SIM
        return TrackingTime(get_clock()->now().nanoseconds());
#else
        return std::chrono::duration_cast<TrackingTime>(std::chrono::steady_clock::now().time_since_epoch());
#endif
    }

    bool fresh(const builtin_interfaces::msg::Time& stamp, TrackingTime timeout = kVisionTimeout) {
        const auto age = (get_clock()->now() - rclcpp::Time(stamp)).nanoseconds();
        return age >= -TrackingTime(kCameraClockLead).count() && age <= timeout.count();
    }

    void reset_target() {
        servo_ = {};
        detour_ = {};
        last_person_.reset();
        last_match_ = {};
        measurement_stamp_ = builtin_interfaces::msg::Time();
    }

    go2::follow::FrontDepth front_depth(const FrameInfo& source, const cv::Mat& depth) const {
        const auto& t = source.left_from_depth;
        const tf2::Transform left_from_depth(tf2::Matrix3x3(t[0], t[1], t[2], t[4], t[5], t[6],
            t[8], t[9], t[10]), tf2::Vector3(t[3], t[7], t[11]));
        const auto mount = base_from_left_ * left_from_depth;
        go2::follow::FrontDepth result;
        for (int v = 0; v < depth.rows; v += 3) {
            const auto* row = depth.ptr<float>(v);
            const double down = (v - source.cy) / source.fy;
            for (int u = 0; u < depth.cols; u += 3) {
                const double d = row[u];
                if (!(d >= 0.25 && d <= kMaxDepth)) continue;
                const auto ray = mount.getBasis() * tf2::Vector3((u - source.cx) / source.fx, down, 1.0);
                if (ray.x() <= 0.1) continue;
                const auto point = mount.getOrigin() + ray * d;
                result.observe(ray.y() / ray.x(), -ray.z() / ray.x(), point.x(), point.y(), point.z());
            }
        }
        return result;
    }

    // Count each LAS2 exposure once, independently of video and command rates.
    void update_front(const FrameInfo& source, const cv::Mat& pixels,
        const builtin_interfaces::msg::Time& stamp) {
        if (!fresh(stamp) || rclcpp::Time(stamp) <= rclcpp::Time(front_stamp_)) return;
        auto view = front_depth(source, pixels);
        std::lock_guard lock(control_mutex_);
        front_ = std::move(view);
        front_stamp_ = stamp;
        new_front_ = true;
    }

    void publish_velocity() {
        std::lock_guard lock(control_mutex_);
        unitree_go2::msg::FollowVelocity out;
        const auto sent = get_clock()->now();
        out.header.stamp = sent;
        const auto now = tracking_now();
        if (now - mode_received_at_ >= 600ms) {
            follow_start_ns_ = 0;
            reset_target();
        }
        out.start_ns = follow_start_ns_;
        if (last_person_ && (now - last_match_ >= kDirectHold || !fresh(stamp_, kDirectHold))) reset_target();
        if (follow_start_ns_ > 0 && last_person_ && now - last_frame_at_ < kVisionTimeout &&
            fresh(stamp_) && fresh(last_frame_stamp_) && fresh(measurement_stamp_) && fresh(front_stamp_)) {
            // A camera clock slightly ahead of ROS must not buy extra control time.
            out.observation_ns = std::min({sent.nanoseconds(), rclcpp::Time(stamp_).nanoseconds(),
                rclcpp::Time(measurement_stamp_).nanoseconds(), rclcpp::Time(front_stamp_).nanoseconds()});
            const auto previous = servo_.tick;
            servo_.command(now, body_range_);
            const auto elapsed = previous == TrackingTime{} ? kCommandPeriod : now - previous;
            const double dt = std::clamp(std::chrono::duration<double>(elapsed).count(), 0.0, 0.06);
            const go2::follow::Motion desired{servo_.forward, servo_.lateral, servo_.turn};
            const auto v = detour_.apply(front_, desired, body_range_ - kFollowDistance, cylinder_offset_, dt,
                std::exchange(new_front_, false), now - last_match_ <= 180ms);
            // Resume acceleration from the actual limited speed after braking or a detour.
            servo_.forward = v.forward;
            if (servo_.retreating) servo_.turn = v.turn;
            out.twist.linear.x = v.forward;
            out.twist.linear.y = v.lateral;
            out.twist.angular.z = v.turn;
        } else {
            servo_ = {};
            detour_ = {};
        }
        commands_->publish(out);
    }

    void reject_frame(const std::exception& ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "stereo follow frame rejected: %s", ex.what());
    }

#ifdef GO2_PERSON_FOLLOW_SIM
    using Image = sensor_msgs::msg::Image;
    using CameraInfo = sensor_msgs::msg::CameraInfo;

    void sim_frame(const Image::ConstSharedPtr& rgb_msg, const Image::ConstSharedPtr& depth_msg,
        const CameraInfo::ConstSharedPtr& intrinsics_msg) {
        const auto& rgb = *rgb_msg;
        const auto& depth = *depth_msg;
        const auto& intrinsics = *intrinsics_msg;
        try {
            const FrameInfo source{rgb.header.stamp, ++frame_index_, intrinsics.k[0], intrinsics.k[4],
                intrinsics.k[2], intrinsics.k[5]};
            if (!fresh(source.stamp, kPreviewTimeout)) return;
            if (!source.valid_intrinsics() || intrinsics.width != kWidth || intrinsics.height != kHeight ||
                rgb.header.frame_id != depth.header.frame_id || rgb.header.frame_id != intrinsics.header.frame_id ||
                !valid_image(rgb, "rgb8", 3) || !valid_image(depth, "32FC1", sizeof(float))) {
                throw std::runtime_error("invalid simulated RGB/depth frame");
            }
            // OpenCV's buffer view takes a mutable pointer even when the pixels are read only.
            const cv::Mat rgb_pixels(kHeight, kWidth, CV_8UC3, const_cast<uint8_t*>(rgb.data.data()));
            const cv::Mat depth_pixels(kHeight, kWidth, CV_32FC1, const_cast<uint8_t*>(depth.data.data()));
            update_front(source, depth_pixels, depth.header.stamp);
            process_frame(source, rgb_pixels, depth_pixels, depth.header.stamp);
        } catch (const std::exception& ex) {
            reject_frame(ex);
        }
    }
#else
    void receive_depth(const Depth& msg) {
        if (!fresh(msg.header.stamp) || (geometry_ && rclcpp::Time(msg.header.stamp) <= rclcpp::Time(geometry_->stamp)))
            return;
        try {
            FrameInfo source{msg.header.stamp, msg.frame_index, msg.fx, msg.fy, msg.cx, msg.cy, msg.left_from_depth};
            if (msg.version != 2 || msg.encoding != 1 || msg.width != kWidth || msg.height != kHeight ||
                !msg.token || msg.stride_bytes < kWidth * sizeof(float) || !source.valid_intrinsics() ||
                !std::all_of(msg.left_from_depth.begin(), msg.left_from_depth.end(),
                    [](double v) { return std::isfinite(v); })) {
                throw std::runtime_error("invalid LAS2 depth descriptor");
            }
            auto pixels = ImportedBuffer(msg.token).copy(kWidth, kHeight, CV_32FC1, msg.stride_bytes);
            update_front(source, pixels, source.stamp);
            depth_pixels_ = std::move(pixels);
            geometry_ = source;
        } catch (const std::exception& error) {
            reject_frame(error);
        }
    }

    void rectify_map(const Intrinsics& camera, const FrameInfo& depth) {
        if (camera.width != 640 || camera.height != 400 || camera.k[0] <= 0 || camera.k[4] <= 0 ||
            camera.d.size() < 4) throw std::runtime_error("invalid left CameraInfo");
        const cv::Matx33d input(camera.k.data());
        const cv::Matx33d output(depth.fx, 0, depth.cx, 0, depth.fy, depth.cy, 0, 0, 1);
        const auto& t = depth.left_from_depth;
        // Rectification rotates left optical rays into the LAS2 frame.
        const cv::Matx33d rotation(t[0], t[4], t[8], t[1], t[5], t[9], t[2], t[6], t[10]);
        const cv::Size size(kWidth, kHeight);
        if (camera.distortion_model == "equidistant") {
            cv::fisheye::initUndistortRectifyMap(input, camera.d, rotation, output, size, CV_32FC1, map_x_, map_y_);
        } else if (camera.distortion_model == "plumb_bob") {
            cv::initUndistortRectifyMap(input, camera.d, rotation, output, size, CV_32FC1, map_x_, map_y_);
        } else {
            throw std::runtime_error("unsupported left camera distortion");
        }
        cv::convertMaps(map_x_, map_y_, fixed_map_, fractions_, CV_16SC2);
    }

    void receive_left(const Left& msg) {
        if (!geometry_ || !camera_ || !fresh(msg.header.stamp)) return;
        // Sample the newest exposure at about 30 Hz from a 60 Hz camera. Never throttle the video encoder.
        const auto ns = rclcpp::Time(msg.header.stamp).nanoseconds();
        if (ns - last_frame_ns_ < 25000000) return;
        try {
            if (msg.version != 1 || msg.width != 640 || msg.height != 400 || !msg.token ||
                msg.pixel_format != MPP_PIXEL_FORMAT_NV12 || msg.plane_num != 2 || msg.plane_stride[0] < msg.width ||
                msg.plane_stride[0] != msg.plane_stride[1] || msg.plane_size[0] != msg.plane_stride[0] * msg.height)
                throw std::runtime_error("expected contiguous 640x400 NV12 left frame");
            if (fixed_map_.empty()) rectify_map(*camera_, *geometry_);
            const auto nv12 = ImportedBuffer(msg.token).copy(640, 600, CV_8UC1, msg.plane_stride[0]);
            cv::Mat raw, rgb;
            cv::cvtColor(nv12, raw, cv::COLOR_YUV2RGB_NV12);
            cv::remap(raw, rgb, fixed_map_, fractions_, cv::INTER_LINEAR);
            auto source = *geometry_;
            source.stamp = msg.header.stamp;
            source.index = msg.frame_index;
            process_frame(source, rgb, depth_pixels_, geometry_->stamp);
        } catch (const std::exception& error) {
            reject_frame(error);
        }
    }
#endif

    // Sample all four edges, since the raw fisheye image bends straight lines.
    nlohmann::json video_box(cv::Rect box) const {
#ifdef GO2_PERSON_FOLLOW_SIM
        return {box.x, box.y, box.width, box.height};
#else
        std::vector<cv::Point> corners;
        for (int i = 0; i <= 8; ++i) {
            const int x = box.x + i * (box.width - 1) / 8;
            const int y = box.y + i * (box.height - 1) / 8;
            for (auto point : {cv::Point(x, box.y), cv::Point(x, box.br().y - 1),
                    cv::Point(box.x, y), cv::Point(box.br().x - 1, y)}) {
                corners.emplace_back(cvRound(map_x_.at<float>(point)), cvRound(map_y_.at<float>(point)));
            }
        }
        const auto r = cv::boundingRect(corners) & cv::Rect(0, 0, 640, 400);
        return {r.x, r.y, r.width, r.height};
#endif
    }

    struct Exposure {
        int64_t ns;
        std::vector<Person> people;
    };

    // A late LAS2 result belongs to the detections at its exposure time. Reject ambiguous associations.
    void measure(std::vector<Person>& people, const cv::Mat& depth, int64_t depth_ns) {
        const Exposure* nearest = nullptr;
        int64_t delta = 50000001;
        for (const auto& frame : history_) {
            const auto gap = std::abs(frame.ns - depth_ns);
            if (gap < delta) {
                delta = gap;
                nearest = &frame;
            }
        }
        if (!nearest) return;
        for (auto& person : people) {
            const auto* candidate = go2::follow::depth_match(person, people, nearest->people);
            if (!candidate) continue;
            const auto roi = sample_rect(candidate->box);
            if (std::any_of(nearest->people.begin(), nearest->people.end(), [&](const auto& other) {
                    return &other != candidate && (roi & other.box).area() > 0;
                })) continue;
            person.depth = depth_at(depth, roi);
        }
    }

    void process_frame(const FrameInfo& source, const cv::Mat& rgb, const cv::Mat& depth,
        const builtin_interfaces::msg::Time& depth_stamp) {
        const auto frame_ns = rclcpp::Time(source.stamp).nanoseconds();
        const auto depth_ns = rclcpp::Time(depth_stamp).nanoseconds();
        if (frame_ns <= last_frame_ns_) return;
        last_frame_ns_ = frame_ns;
        auto people = detector_.detect(rgb);
        for (auto& person : people) {
            person.depth_roi = sample_rect(person.box);
        }
        history_.push_back({frame_ns, people});
        while (history_.size() > 16 || history_.front().ns < frame_ns - 350000000) {
            history_.pop_front();
        }
        const auto aligned = depth_ns <= frame_ns + 50000000 && fresh(depth_stamp);
        if (aligned) measure(people, depth, depth_ns);

        // Nonblocking, on the image callback group. Never touch the serial port from the command timer.
        const auto uwb_range = uwb_.read_latest(TrackingTime(get_clock()->now().nanoseconds()));
        const rclcpp::Time radio_stamp(uwb_.received().count(), RCL_ROS_TIME);
        std::unique_lock lock(control_mutex_);
        const auto session = follow_start_ns_;
        std::optional<cv::Rect> tracked, predicted;
        std::optional<double> rotation;
        double dt = 0.0;
        if (session > 0 && last_person_ && fresh(source.stamp)) {
            // Frame and mode callbacks share the mutually exclusive callback group.
            // Leave the 25 Hz velocity watchdog free during model inference.
            const auto previous_ns = rclcpp::Time(stamp_).nanoseconds();
            dt = (frame_ns - previous_ns) * 1e-9;
            {
                std::lock_guard guard(gyro_mutex_);
                rotation = gyro_.between(previous_ns, frame_ns);
            }
            const auto& box = last_person_->box;
            const auto c = center(box);
            const auto search = motion_.predict(std::atan2(c.x - source.cx, source.fx),
                std::atan2(c.y - source.cy, source.fy), source.fx, source.fy,
                box.width, box.height, dt, rotation);
            predicted = box;
            predicted->x = std::clamp(box.x + cvRound(search.dx), 0, kWidth - box.width);
            predicted->y = std::clamp(box.y + cvRound(search.dy), 0, kHeight - box.height);

            lock.unlock();
            tracked = tracker_.track(rgb, *predicted, static_cast<float>(search.factor));
            lock.lock();
            if (session != follow_start_ns_ || !last_person_) return;
        }
        const auto current = tracking_now();
        const bool valid = fresh(source.stamp) && frame_ns >= session;
        if (valid) {
            last_frame_at_ = current;
            last_frame_stamp_ = source.stamp;
        }
        const auto* previous = session > 0 && last_person_ ? &*last_person_ : nullptr;
        const bool radio_ready = uwb_range && fresh(radio_stamp) && radio_stamp.nanoseconds() >= session;
        auto match = valid && fresh(depth_stamp) && depth_ns >= session ?
            select_person(people, previous, tracked, predicted, radio_ready) : nullptr;
        bool using_uwb = false;
        if (match) {
            const auto& person = *match;
            using_uwb = !person.depth;
            const double image_right = std::atan2(center(person.box).x - source.cx, source.fx);
            const auto sample = center(*person.depth_roi);
            // A radio range is already in metres at the robot. It is not optical Z.
            // In fallback use only the rotated camera ray for steering, with no UWB angle.
            const auto& t = source.left_from_depth;
            const tf2::Matrix3x3 rotation_to_left(t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]);
            const tf2::Vector3 ray((sample.x - source.cx) / source.fx, (sample.y - source.cy) / source.fy, 1);
            const auto left = rotation_to_left * ray;
            const auto body = using_uwb ? base_from_left_.getBasis() * left :
                base_from_left_ * (left * person.depth.value() + tf2::Vector3(t[3], t[7], t[11]));
            body_range_ = using_uwb ? *uwb_range + kUwbForwardOffset : std::hypot(body.x(), body.y());
            yaw_ = std::atan2(body.y(), body.x());
            if (!std::isfinite(body_range_) || !std::isfinite(yaw_) || body.x() <= 0.0) {
                reset_target();
                match = nullptr;
            } else {
                if (session > 0) {
                    const double down = std::atan2(center(person.box).y - source.cy, source.fy);
                    if (previous) {
                        motion_.observe(image_right, down, dt, rotation);
                    } else {
                        tracker_.initialize(rgb, person.box);
                        motion_.reset(image_right, down);
                    }
                    const auto stamp = using_uwb ? radio_stamp : rclcpp::Time(depth_stamp);
                    const bool new_range = stamp > rclcpp::Time(measurement_stamp_);
                    servo_.observe(body_range_, yaw_, current, motion_.steering_lead(yaw_), new_range, using_uwb);
                    measurement_stamp_ = stamp;
                }
                last_person_ = person;
                last_match_ = current;
                stamp_ = source.stamp;
            }
        } else {
            servo_.stop_retreat();
        }
        const auto with_depth = std::count_if(people.begin(), people.end(),
            [](const Person& person) { return person.depth.has_value(); });
        nlohmann::json info{{"frame_index", source.index}, {"people", people.size()},
            {"uwb_ready", radio_ready}, {"uwb_active", using_uwb && match != nullptr},
            {"people_with_depth", with_depth}, {"fresh", valid}, {"local_avoid", true},
            {"depth_fresh", fresh(front_stamp_)}, {"detour", detour_.state},
            {"locked", match != nullptr}, {"avtrack", session > 0 && previous != nullptr}};
        if (match) {
            info["body_range_m"] = body_range_;
            info["yaw_rad"] = yaw_;
        }
        lock.unlock();
        info["depth_ns"] = depth_ns;
        info["stamp_ns"] = frame_ns;
        auto& boxes = info["boxes"] = nlohmann::json::array();
        for (const auto& person : people) {
            const bool locked = match == &person;
            boxes.push_back({{"box", video_box(person.box)}, {"roi", video_box(*person.depth_roi)},
                {"locked", locked}, {"range_source", locked && using_uwb ? "uwb" : (person.depth ? "depth" : "none")},
                {"meters", locked && using_uwb ? body_range_ : person.depth.value_or(0.F)}});
        }
        std_msgs::msg::String status;
        status.data = info.dump();
        state_->publish(status);
    }

    std::deque<Exposure> history_;
    builtin_interfaces::msg::Time measurement_stamp_;
    Detector detector_;
    AvTracker tracker_;
    go2::follow::BoxMotion motion_;
    go2::follow::YawHistory gyro_;
    std::mutex gyro_mutex_;
    rclcpp::CallbackGroup::SharedPtr imu_group_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;
    go2::follow::FrontDepth front_;
    go2::follow::Detour detour_;
    builtin_interfaces::msg::Time front_stamp_;
    double cylinder_offset_{};
    bool new_front_{};
    DirectFollow servo_;
    double body_range_{};
    tf2::Transform base_from_left_;
    go2::follow::UwbRange uwb_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr uwb_sub_;
#ifdef GO2_PERSON_FOLLOW_SIM
    rclcpp::Subscription<Image>::SharedPtr sim_rgb_sub_, sim_depth_sub_;
    rclcpp::Subscription<CameraInfo>::SharedPtr sim_info_sub_;
    Image::ConstSharedPtr sim_depth_;
    CameraInfo::ConstSharedPtr sim_info_;
    uint32_t frame_index_{};
#else
    rclcpp::Subscription<Depth>::SharedPtr depth_sub_;
    rclcpp::Subscription<Left>::SharedPtr left_sub_;
    rclcpp::Subscription<Intrinsics>::SharedPtr info_sub_;
    Intrinsics::ConstSharedPtr camera_;
    std::optional<FrameInfo> geometry_;
    cv::Mat depth_pixels_, map_x_, map_y_, fixed_map_, fractions_;
#endif
    rclcpp::Publisher<unitree_go2::msg::FollowVelocity>::SharedPtr commands_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;

    int64_t follow_start_ns_{}, last_frame_ns_{};
    TrackingTime last_frame_at_{}, last_match_{}, mode_received_at_{};
    builtin_interfaces::msg::Time stamp_, last_frame_stamp_;
    double yaw_{};
    rclcpp::CallbackGroup::SharedPtr command_group_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::mutex control_mutex_;
    std::optional<Person> last_person_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
#ifndef GO2_PERSON_FOLLOW_SIM
    if (SYS_Init() != 0) return 1;
#endif
    int result = 0;
    try {
        auto node = std::make_shared<PersonFollow>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& ex) {
        RCLCPP_ERROR(rclcpp::get_logger("go2_person_follow"), "%s", ex.what());
        result = 1;
    }
#ifndef GO2_PERSON_FOLLOW_SIM
    SYS_Exit();
#endif
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}

#else  // GO2_FOLLOW_EIS

#include <sys/stat.h>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <mpp_msgs/msg/mpp_video_frame_desc.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include "follow.hpp"

#define CL_HPP_ENABLE_EXCEPTIONS
#define CL_HPP_TARGET_OPENCL_VERSION 200
#define CL_HPP_MINIMUM_OPENCL_VERSION 120
#include <CL/opencl.hpp>
#ifdef GO2_EIS_GLES
#include <drm_fourcc.h>
#include <fcntl.h>
#include <gbm.h>
#include <unistd.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#endif

#include <sys_api.h>
#include <vb_api.h>

namespace go2::preview {

// OpenCL grid rendering for the default camera profile.
namespace {
// Sample the original eye directly from the packed stereo NV12 frame. The
// mesh and all detection coordinates stay in the calibrated 640x400 space.
constexpr char kSource[] = R"CLC(
__kernel void warp(__global const uchar* src, __global uchar* dst, __global const float2* grid,
                    int stride, int crop) {
    int x = get_global_id(0), y = get_global_id(1);
    int k = (y / 16) * 41 + x / 16;
    float2 t = (float2)(x % 16, y % 16) / 16.0f;
    float2 p = mix(mix(grid[k], grid[k+1], t.x), mix(grid[k+41], grid[k+42], t.x), t.y);
    int height = 400;
    int offset = 0;
    float luma;
    if (crop >= 0) {
        height = 1200;
        offset = crop;
        p = clamp(p * 3.0f, (float2)(1), (float2)(1917.99f, 1197.99f));
        // Separable three-tap filtering around the nearest source pixel
        // suppresses aliasing when shrinking the original 1920x1200 eye.
        float2 center = floor(p + 0.5f);
        float2 d = (p - center) * 0.5f;
        float3 wx = (float3)(0.25f-d.x, 0.5f, 0.25f+d.x);
        float3 wy = (float3)(0.25f-d.y, 0.5f, 0.25f+d.y);
        int i = ((int)center.y - 1) * stride + (int)center.x - 1 + offset;
        float3 a = convert_float3(vload3(0, src+i));
        float3 b = convert_float3(vload3(0, src+i+stride));
        float3 c = convert_float3(vload3(0, src+i+2*stride));
        luma = dot(wx, a*wy.x + b*wy.y + c*wy.z);
    } else {
        p = clamp(p, (float2)(0), (float2)(637.99f, 397.99f));
        int i = (int)p.y * stride + (int)p.x;
        float2 w = p - floor(p);
        float2 row = mix(convert_float2(vload2(0, src+i)), convert_float2(vload2(0, src+i+stride)), w.y);
        luma = mix(row.x, row.y, w.x);
    }
    dst[y*640+x] = convert_uchar_sat_rte(luma);
    if ((x | y) & 1) return;
    p *= 0.5f;
    int i = (height + (int)p.y) * stride + offset + 2*(int)p.x;
    float2 w = p - floor(p);
    float4 uv = mix(convert_float4(vload4(0, src+i)), convert_float4(vload4(0, src+i+stride)), w.y);
    vstore2(convert_uchar2_sat_rte(mix(uv.xy, uv.zw, w.x)), 0, dst+(400+y/2)*640+x);
}
)CLC";

void check(cl_int rc) {
    if (rc != CL_SUCCESS) throw std::runtime_error("OpenCL DMA-BUF error " + std::to_string(rc));
}
}  // namespace

struct OpenClWarp final : Warp {
    cl::Context context{CL_DEVICE_TYPE_GPU};
    cl::CommandQueue queue{context};
    cl::Program program{context, kSource};
    cl::Kernel kernel;
    cl::Buffer coordinates{context, CL_MEM_READ_ONLY, sizeof(WarpGrid)};
    clImportMemoryARM_fn import_dmabuf{};
    clEnqueueAcquireExternalMemObjectsKHR_fn acquire{};
    clEnqueueReleaseExternalMemObjectsKHR_fn release{};
    std::map<std::tuple<dev_t, ino_t, off_t>, cl::Buffer> buffers;

    OpenClWarp() {
        const auto platform = queue.getInfo<CL_QUEUE_DEVICE>().getInfo<CL_DEVICE_PLATFORM>();
        auto symbol = [&](const char* name) { return clGetExtensionFunctionAddressForPlatform(platform(), name); };
        import_dmabuf = reinterpret_cast<clImportMemoryARM_fn>(symbol("clImportMemoryARM"));
        acquire = reinterpret_cast<clEnqueueAcquireExternalMemObjectsKHR_fn>(
            symbol("clEnqueueAcquireExternalMemObjectsKHR"));
        release = reinterpret_cast<clEnqueueReleaseExternalMemObjectsKHR_fn>(
            symbol("clEnqueueReleaseExternalMemObjectsKHR"));
        if (!import_dmabuf || !acquire || !release) throw std::runtime_error("GPU lacks DMA-BUF support");
        try {
            program.build();
        } catch (const cl::Error&) {
            throw std::runtime_error(program.getBuildInfo<CL_PROGRAM_BUILD_LOG>(queue.getInfo<CL_QUEUE_DEVICE>()));
        }
        kernel = cl::Kernel(program, "warp");
    }

    cl::Buffer buffer(int fd, int bytes) {
        struct stat info{};
        if (fstat(fd, &info) || info.st_size < bytes) throw std::runtime_error("short NV12 DMA-BUF");
        const auto key = std::make_tuple(info.st_dev, info.st_ino, info.st_size);
        auto it = buffers.find(key);
        if (it != buffers.end()) return it->second;
        if (buffers.size() >= 24) buffers.clear();
        const cl_import_properties_arm props[] = {CL_IMPORT_TYPE_ARM, CL_IMPORT_TYPE_DMA_BUF_ARM, 0};
        cl_int rc{};
        cl::Buffer memory(import_dmabuf(context(), CL_MEM_READ_WRITE, props, &fd, info.st_size, &rc));
        check(rc);
        buffers.emplace(key, memory);
        return memory;
    }

    void render(int input_fd, int output_fd, int stride, int crop, const WarpMap& map) override;
};

std::unique_ptr<Warp> Warp::opencl() {
    return std::make_unique<OpenClWarp>();
}

void OpenClWarp::render(int input_fd, int output_fd, int stride, int crop, const WarpMap& map) {
    auto source = buffer(input_fd, stride * (crop < 0 ? 600 : 1800));
    auto target = buffer(output_fd, 640 * 600);
    cl_mem objects[] = {source(), target()};
    kernel.setArg(0, source);
    kernel.setArg(1, target);
    kernel.setArg(2, coordinates);
    kernel.setArg(3, stride);
    kernel.setArg(4, crop);
    queue.enqueueWriteBuffer(coordinates, CL_TRUE, 0, sizeof(map.grid), map.grid.data());
    check(acquire(queue(), 2, objects, 0, nullptr, nullptr));
    const size_t size[] = {640, 400};
    const cl_int run = clEnqueueNDRangeKernel(queue(), kernel(), 2, nullptr, size, nullptr, 0, nullptr, nullptr);
    const cl_int released = release(queue(), 2, objects, 0, nullptr, nullptr);
    queue.finish();
    check(run);
    check(released);
}

#ifdef GO2_EIS_GLES
// EDU1 per-pixel mapping and Lanczos4 sampling.
namespace {
constexpr char kVertex[] = R"GLSL(#version 300 es
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    gl_Position = vec4(2.0 * p - 1.0, 0.0, 1.0);
}
)GLSL";

constexpr char kFragment[] = R"GLSL(#version 300 es
precision highp float;
precision highp int;
uniform highp sampler2D imagePlane;
uniform mat3 rotation;
uniform vec4 lens;
uniform vec4 distortion;
uniform float fov;
uniform float fieldLimit;
uniform int scale;
uniform vec4 weights[64];
layout(location = 0) out vec4 color;

vec2 sampleAt(ivec2 pixel, ivec2 size, vec2 border) {
    if (any(lessThan(pixel, ivec2(0))) || any(greaterThanEqual(pixel, size))) return border;
    return texelFetch(imagePlane, pixel, 0).rg;
}

void main() {
    // NV12 row zero is row zero in both imported images. The reference
    // uses integer output coordinates and the even luma ray for each UV pair.
    vec2 pixel = floor(gl_FragCoord.xy) * float(scale);
    vec3 ray = rotation * vec3((pixel - vec2(320, 200)) * fov / lens.xy, 1.0);
    float radius = length(ray.xy);
    float theta = atan(radius, ray.z);
    vec2 border = vec2(scale == 1 ? 0.0 : 128.0 / 255.0);
    if (theta > fieldLimit) {
        color = vec4(border, 0.0, 1.0);
        return;
    }
    float t = theta * theta;
    vec4 k = distortion;
    float td = theta * (1.0 + t * (k.x + t * (k.y + t * (k.z + t * k.w))));
    vec2 p = (lens.zw + lens.xy * ray.xy * (td / max(radius, 1e-12))) / float(scale);

    // Eight taps in each direction, with the same 32 phases as the CPU sampler.
    ivec2 phase = ivec2(round((p - 3.0) * 32.0));
    ivec2 start = phase >> 5;
    ivec2 index = (phase & 31) * 2;
    vec4 wx0 = weights[index.x], wx1 = weights[index.x + 1];
    vec4 wy0 = weights[index.y], wy1 = weights[index.y + 1];
    ivec2 size = textureSize(imagePlane, 0);
    vec2 total = vec2(0.0);
    // Use constant texture offsets for complete windows and pad only edge taps.
    if (all(greaterThanEqual(start, ivec2(0))) && all(lessThanEqual(start + 8, size))) {
        for (int j = 0; j < 8; ++j) {
            ivec2 q = start + ivec2(0, j);
            vec2 row =
                texelFetchOffset(imagePlane, q, 0, ivec2(0, 0)).rg * wx0.x +
                texelFetchOffset(imagePlane, q, 0, ivec2(1, 0)).rg * wx0.y +
                texelFetchOffset(imagePlane, q, 0, ivec2(2, 0)).rg * wx0.z +
                texelFetchOffset(imagePlane, q, 0, ivec2(3, 0)).rg * wx0.w +
                texelFetchOffset(imagePlane, q, 0, ivec2(4, 0)).rg * wx1.x +
                texelFetchOffset(imagePlane, q, 0, ivec2(5, 0)).rg * wx1.y +
                texelFetchOffset(imagePlane, q, 0, ivec2(6, 0)).rg * wx1.z +
                texelFetchOffset(imagePlane, q, 0, ivec2(7, 0)).rg * wx1.w;
            total += row * weights[index.y + j / 4][j % 4];
        }
    } else {
        for (int j = 0; j < 8; ++j) {
            ivec2 q = start + ivec2(0, j);
            vec2 row = vec2(0.0);
            for (int i = 0; i < 4; ++i) {
                row += sampleAt(q + ivec2(i, 0), size, border) * wx0[i];
                row += sampleAt(q + ivec2(i + 4, 0), size, border) * wx1[i];
            }
            total += row * (j < 4 ? wy0[j] : wy1[j - 4]);
        }
    }
    color = vec4(floor(clamp(total, 0.0, 1.0) * 255.0) / 255.0, 0.0, 1.0);
}
)GLSL";

// The online reference quantizes the fractional pixel to 32 phases.
std::array<float, 32 * 8> lanczos_weights() {
    std::array<float, 32 * 8> weights{};
    weights[3] = 1;
    for (int phase = 1; phase < 32; ++phase) {
        float sum = 0;
        for (int i = 0; i < 8; ++i) {
            const double a = M_PI * (i - 3 - phase / 32.0);
            const float weight = 4 * std::sin(a) * std::sin(a / 4) / (a * a);
            weights[phase * 8 + i] = weight;
            sum += weight;
        }
        for (int i = 0; i < 8; ++i) weights[phase * 8 + i] /= sum;
    }
    return weights;
}

void check_gl(const char* operation) {
    const auto error = glGetError();
    if (error != GL_NO_ERROR) throw std::runtime_error(std::string(operation) + ": GL " + std::to_string(error));
}

void require_egl(bool ok, const char* operation) {
    if (!ok) throw std::runtime_error(std::string(operation) + ": EGL " + std::to_string(eglGetError()));
}

// The ROS executor may run consecutive callbacks on different threads.
class Current {
public:
    Current(EGLDisplay display, EGLContext context) : display_(display) {
        require_egl(eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, context), "bind EIS context");
    }
    ~Current() {
        // Complete any submitted plane before returning DMA buffers, even on error.
        glFinish();
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    }

private:
    EGLDisplay display_;
};

void attach(GLuint program, GLenum type, const char* source) {
    const GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    GLint ok{};
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024]{};
        glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        glDeleteShader(shader);
        throw std::runtime_error(std::string("EIS shader: ") + log);
    }
    glAttachShader(program, shader);
    glDeleteShader(shader);
}

class GlesWarp final : public Warp {
public:
    ~GlesWarp() override {
        if (context_) eglDestroyContext(display_, context_);
        if (display_) eglTerminate(display_);
        if (gbm_) gbm_device_destroy(gbm_);
        if (fd_ >= 0) close(fd_);
    }

    void init() {
        fd_ = open("/dev/dri/renderD128", O_RDWR | O_CLOEXEC);
        if (fd_ < 0 || !(gbm_ = gbm_create_device(fd_))) throw std::runtime_error("cannot open EIS render device");
        display_ = eglGetPlatformDisplay(EGL_PLATFORM_GBM_KHR, gbm_, nullptr);
        require_egl(display_ && eglInitialize(display_, nullptr, nullptr), "initialize EGL");
        require_egl(eglBindAPI(EGL_OPENGL_ES_API), "bind GLES");
        const EGLint config_attrs[] = {EGL_SURFACE_TYPE, 0, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_NONE};
        EGLConfig config{};
        EGLint count{};
        require_egl(eglChooseConfig(display_, config_attrs, &config, 1, &count) && count, "choose GLES config");
        const EGLint attrs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
        context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, attrs);
        require_egl(context_ != EGL_NO_CONTEXT, "create GLES context");
        Current active(display_, context_);
        bind_image_ = reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
            eglGetProcAddress("glEGLImageTargetTexture2DOES"));
        if (!bind_image_) throw std::runtime_error("missing GL_OES_EGL_image");
        program_ = glCreateProgram();
        attach(program_, GL_VERTEX_SHADER, kVertex);
        attach(program_, GL_FRAGMENT_SHADER, kFragment);
        glLinkProgram(program_);
        GLint ok{};
        glGetProgramiv(program_, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[1024]{};
            glGetProgramInfoLog(program_, sizeof(log), nullptr, log);
            throw std::runtime_error(std::string("link EIS shader: ") + log);
        }
        glUseProgram(program_);
        glDisable(GL_DITHER);
        glUniform1i(location("imagePlane"), 0);
        const auto weights = lanczos_weights();
        glUniform4fv(location("weights[0]"), 64, weights.data());
        glGenFramebuffers(1, &framebuffer_);
        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
        glGenTextures(2, textures_);
        check_gl("initialize EIS shader");
    }

    void render(int input_fd, int output_fd, int stride, int crop, const WarpMap& map) override {
        if (!map.per_pixel || crop >= 0 || stride < 640 || stride > 4096)
            throw std::invalid_argument("unexpected EDU frame layout");
        check_buffer(input_fd, stride * 600);
        check_buffer(output_fd, 640 * 600);
        Current active(display_, context_);
        glUniformMatrix3fv(location("rotation"), 1, GL_FALSE, map.rotation.data());
        glUniform4fv(location("lens"), 1, map.intrinsics.data());
        glUniform4fv(location("distortion"), 1, map.distortion.data());
        glUniform1f(location("fov"), map.fov);
        glUniform1f(location("fieldLimit"), map.field_limit);
        for (int scale : {1, 2}) {
            plane(textures_[1], output_fd, 640, scale);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, textures_[1], 0);
            if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
                throw std::runtime_error("incomplete NV12 render target");
            plane(textures_[0], input_fd, stride, scale);
            glViewport(0, 0, 640 / scale, 400 / scale);
            glUniform1i(location("scale"), scale);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            check_gl("render EIS plane");
        }
    }

private:
    static void check_buffer(int fd, int bytes) {
        struct stat info{};
        if (fstat(fd, &info) || info.st_size < bytes) throw std::runtime_error("short NV12 DMA-BUF");
    }

    GLint location(const char* name) const {
        const GLint id = glGetUniformLocation(program_, name);
        if (id < 0) throw std::runtime_error(std::string("missing EIS uniform ") + name);
        return id;
    }

    void plane(GLuint texture, int fd, int stride, int scale) {
        const EGLAttrib attrs[] = {
            EGL_WIDTH, 640 / scale, EGL_HEIGHT, 400 / scale,
            EGL_LINUX_DRM_FOURCC_EXT, scale == 1 ? DRM_FORMAT_R8 : DRM_FORMAT_GR88,
            EGL_DMA_BUF_PLANE0_FD_EXT, fd, EGL_DMA_BUF_PLANE0_PITCH_EXT, stride,
            EGL_DMA_BUF_PLANE0_OFFSET_EXT, scale == 1 ? 0 : 400 * stride, EGL_NONE};
        EGLImage image = eglCreateImage(display_, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attrs);
        require_egl(image != EGL_NO_IMAGE, "import NV12 DMA plane");
        glBindTexture(GL_TEXTURE_2D, texture);
        bind_image_(GL_TEXTURE_2D, image);
        eglDestroyImage(display_, image);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        check_gl("bind NV12 DMA plane");
    }

    int fd_{-1};
    gbm_device* gbm_{};
    EGLDisplay display_{EGL_NO_DISPLAY};
    EGLContext context_{EGL_NO_CONTEXT};
    PFNGLEGLIMAGETARGETTEXTURE2DOESPROC bind_image_{};
    GLuint program_{}, framebuffer_{}, textures_[2]{};
};
}  // namespace

std::unique_ptr<Warp> Warp::gles() {
    auto gpu = std::make_unique<GlesWarp>();
    gpu->init();
    return gpu;
}
#else
std::unique_ptr<Warp> Warp::gles() {
    throw std::runtime_error("EDU1 requires a build with OpenGL ES support");
}
#endif  // GO2_EIS_GLES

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
    Preview() : Node("go2_follow_eis"), edu_online_(declare_parameter("edu_online", false)),
        motion_(mount(), declare_parameter("imu_hz", 600.0)), map_(edu_online_) {
        const auto qos = rclcpp::SensorDataQoS().keep_last(1);
        output_ = create_publisher<Frame>("/go2/person_follow/preview_frame", qos);
        status_ = create_publisher<Text>("/go2/person_follow/preview_status", 1);
        enabled_ = create_subscription<Flag>("/go2/person_follow/eis", rclcpp::QoS(1).transient_local(),
            [this](Flag::ConstSharedPtr m) { requested_ = m->data; });
        if (edu_online_) {
            const auto k = declare_parameter("intrinsics", std::vector<double>{});
            const auto d = declare_parameter("distortion", std::vector<double>{});
            if (k.size() != 4) throw std::invalid_argument("missing EDU left eye intrinsics");
            lens_.emplace(k[0], k[1], k[2], k[3], d, declare_parameter("field_limit", 1.17), 0.0);
        }
        info_ = create_subscription<Info>("/camera/left/camera_info", qos, [this](Info::ConstSharedPtr m) {
            if (lens_ || m->width != 640 || m->height != 400 || m->distortion_model != "equidistant") return;
            try {
                lens_.emplace(m->k[0], m->k[4], m->k[2], m->k[5], m->d);
            } catch (const std::exception& error) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
            }
        });
        shift_ms_ = declare_parameter("imu_shift_ms", 0.0);
        shift_ns_ = std::llround(shift_ms_ * 1e6);
        imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions options;
        options.callback_group = imu_group_;
        imu_ = create_subscription<Imu>("/camera/imu/data_raw", rclcpp::SensorDataQoS().keep_last(256),
            [this](Imu::ConstSharedPtr m) {
                const auto& w = m->angular_velocity;
                const auto& a = m->linear_acceleration;
                const std::lock_guard lock(imu_lock_);
                const auto ns = rclcpp::Time(m->header.stamp).nanoseconds();
                if (edu_online_)
                    motion_.push_camera_imu(ns - shift_ns_, {w.x, w.y, w.z}, {a.x, a.y, a.z});
                else
                    motion_.push(ns * 1e-6 - shift_ms_, {w.x, w.y, w.z}, {a.x, a.y, a.z});
            }, options);
        boxes_ = create_subscription<Text>("/go2/person_follow/status", 1,
            [this](Text::ConstSharedPtr m) { overlay(m->data); });
        crop_ = declare_parameter("left_crop_x", -1);
        if (!edu_online_ && (crop_ == 160 || crop_ == 2080)) {
            full_ = create_subscription<Frame>("/camera/full/frame_desc", rclcpp::SensorDataQoS().keep_last(4),
                [this](Frame::ConstSharedPtr m) {
                    originals_.push_back(m);
                    if (originals_.size() > 10) originals_.pop_front();
                });
        }
        frames_ = create_subscription<Frame>("/camera/left/frame_desc", qos,
            [this](Frame::ConstSharedPtr m) { enqueue(m); });
        try {
            gpu_ = edu_online_ ? Warp::gles() : Warp::opencl();
            VbPoolCfg cfg{};
            cfg.u32BufCnt = 8;
            cfg.u32BufSize = 640 * 600;
            cfg.eModId = MPP_ID_V2D;
            cfg.eRemapMode = VBUF_REMAP_MODE_NOCACHE;
            pool_ = VB_CreatePool(&cfg);
            if (!pool_) throw std::runtime_error("preview pool creation failed");
            if (edu_online_)
                RCLCPP_INFO(get_logger(), "EDU online EIS: 640x400 OpenGL ES, relative time, Lanczos4, zero lookahead");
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

    Eigen::Matrix3d mount() {
        auto p = declare_parameter("camera_from_imu", std::vector<double>{});
        if (p.size() != 9) throw std::invalid_argument("invalid camera mount");
        const Eigen::Matrix3d matrix = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(p.data());
        if (edu_online_ && (!(matrix.transpose() * matrix).isApprox(Eigen::Matrix3d::Identity(), 1e-3) ||
                !(matrix.determinant() > 0.99))) {
            throw std::invalid_argument("invalid EDU camera rotation");
        }
        const Q q(matrix);
        if (!(q.norm() > .99 && q.norm() < 1.01)) throw std::invalid_argument("invalid camera rotation");
        return matrix;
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

    void render(Frame& f) {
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
        gpu_->render(input.fd(), output.fd(), stride, crop, map_);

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
        if (edu_online_) {
            preview(*next);
            return;
        }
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
        double ms = 0;
        if (edu_online_) {
            const std::lock_guard lock(imu_lock_);
            ms = motion_.exposure_ms(ns);
        } else {
            ms = ns * 1e-6;
        }
        Frame frame = input;
        if (requested_ && lens_ && gpu_) {
            try {
                std::vector<eis::Pose> poses;
                {
                    const std::lock_guard lock(imu_lock_);
                    poses = motion_.window(ms, edu_online_);
                }
                if (!poses.empty()) {
                    history_ms_ = ms - poses.front().time_ms;
                    ahead_ms_ = poses.back().time_ms - ms;
                    const auto view = lens_->project(poses, ms, map_);
                    render(frame);
                    projection = view;
                    fov_ = view.fov;
                    ++warped_;
                }
            } catch (const std::exception& error) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Raw preview: %s", error.what());
            }
        }
        history_.push_back({ns, projection});
        if (history_.size() > 24) history_.pop_front();
        output_->publish(projection ? frame : input);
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

    const bool edu_online_;
    Motion motion_;
    WarpMap map_;
    int64_t shift_ns_{};
    double shift_ms_{}, history_ms_{}, ahead_ms_{};
    std::deque<std::pair<int64_t, Frame::ConstSharedPtr>> frames_waiting_;
    std::deque<std::pair<int64_t, nlohmann::json>> pending_;
    std::mutex imu_lock_;
    rclcpp::CallbackGroup::SharedPtr imu_group_;
    std::optional<Lens> lens_;
    std::unique_ptr<Warp> gpu_;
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

#endif  // GO2_FOLLOW_EIS
