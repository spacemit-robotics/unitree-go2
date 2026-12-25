// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_UWB_HPP
#define FOLLOW_UWB_HPP

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include "follow_limits.hpp"

namespace go2::follow {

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

#endif
