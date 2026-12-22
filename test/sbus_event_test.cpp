/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
// Exercise the event bridge and receiver recovery using pseudo-terminals.
#define main sbus_teleop_entry
#include "../src/sbus_teleop_node.cpp"
#undef main

#include <cassert>
#include <cstdlib>
#include <fcntl.h>
#include <thread>
#include <unistd.h>

namespace {

struct SbusTeleopTestAccess {
    static void check_receiver_recovery() {
        char directory[] = "/tmp/go2-sbus-recovery-XXXXXX";
        assert(mkdtemp(directory));
        const std::string device = std::string(directory) + "/receiver";
        rclcpp::NodeOptions options;
        options.append_parameter_override("device", device);
        options.append_parameter_override("shared_control", true);
        auto teleop = std::shared_ptr<SbusTeleopNode>(new SbusTeleopNode(true, options));
        assert(!teleop->receiver_started_ && !teleop->valid_frame_received_);
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(teleop);
        const auto wait_for = [&](const std::function<bool()>& ready) {
            const auto deadline = Clock::now() + std::chrono::seconds(3);
            while (!ready() && Clock::now() < deadline) {
                executor.spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            assert(ready());
        };
        const auto attach = [&]() {
            const int master = posix_openpt(O_RDWR | O_NOCTTY);
            assert(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0);
            assert(unlink(device.c_str()) == 0 || errno == ENOENT);
            assert(symlink(ptsname(master), device.c_str()) == 0);
            return master;
        };
        std::array<std::uint8_t, 25> frame{};
        frame[0] = 0x0f;
        int master = attach();
        wait_for([&] { return teleop->receiver_started_; });
        assert(write(master, frame.data(), frame.size()) == static_cast<ssize_t>(frame.size()));
        wait_for([&] { return teleop->valid_frame_received_; });
        const auto previous_frame = teleop->last_frame_;
        assert(close(master) == 0);
        wait_for([&] { return rc_receiver_last_error(teleop->receiver_.get()) != 0; });
        master = attach();
        wait_for([&] { return teleop->receiver_started_ && rc_receiver_last_error(teleop->receiver_.get()) == 0; });
        assert(write(master, frame.data(), frame.size()) == static_cast<ssize_t>(frame.size()));
        wait_for([&] { return teleop->last_frame_ > previous_frame; });
        executor.remove_node(teleop);
        teleop.reset();
        assert(close(master) == 0);
        assert(unlink(device.c_str()) == 0);
        assert(rmdir(directory) == 0);
    }

    static void check_mode_mapping() {
        auto teleop = std::shared_ptr<SbusTeleopNode>(new SbusTeleopNode(false));
        const std::array<std::string, 18> modes = {
            "terrain", "wave", "sit", "web", "navigation", "ai_agent",
            "forward_jump", "", "walk", "", "", "", "", "", "", "", "", ""};
        rc_receiver_frame_t frame{};
        for (int slot = 1; slot <= 18; ++slot) {
            const int group = (slot - 1) % 9;
            frame.channels[7] = slot >= 10 ? RC_RECEIVER_CHANNEL_MAX : 0;  // B
            frame.channels[5] = (group / 3) * RC_RECEIVER_CHANNEL_MAX / 2;  // F
            frame.channels[4] = (group % 3) * RC_RECEIVER_CHANNEL_MAX / 2;  // E
            assert(teleop->selected_slot(frame) == slot);
            assert(teleop->mode_for_slot(slot) == modes[slot - 1]);
            teleop->person_follow_enabled_ = true;
            assert(teleop->mode_for_slot(slot) == (slot == 11 ? "person_follow" : modes[slot - 1]));
            teleop->person_follow_enabled_ = false;
        }
    }
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("sbus_event_test");
    const auto executor_thread = std::this_thread::get_id();
    unsigned calls = 0;
    auto event = std::make_shared<SbusFrameEvent>([&](const SbusFrameEvent::Batch& batch) {
        assert(std::this_thread::get_id() == executor_thread);
        assert(!batch.overflow && batch.count == 2);
        assert(batch.samples[0].frame.channels[0] == 101);
        assert(batch.samples[1].frame.channels[0] == 202);
        assert(batch.samples[0].received <= batch.samples[1].received);
        ++calls;
    });
    node->get_node_waitables_interface()->add_waitable(event, nullptr);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin_some();
    assert(calls == 0);
    std::thread producer([&] {
        rc_receiver_frame_t frame{};
        frame.channels[0] = 101;
        event->push(frame);
        frame.channels[0] = 202;
        event->push(frame);
    });
    producer.join();
    for (int attempt = 0; attempt < 100 && calls == 0; ++attempt) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    assert(calls == 1);
    executor.spin_some();
    assert(calls == 1);
    rc_receiver_frame_t frame{};
    for (int i = 0; i < 65; ++i) event->push(frame);
    auto data = event->take_data();
    auto batch = std::static_pointer_cast<SbusFrameEvent::Batch>(data);
    assert(batch->overflow && batch->count == 64);
    data = event->take_data();
    batch = std::static_pointer_cast<SbusFrameEvent::Batch>(data);
    assert(!batch->overflow && batch->count == 0);
    node->get_node_waitables_interface()->remove_waitable(event, nullptr);
    executor.remove_node(node);
    SbusTeleopTestAccess::check_mode_mapping();
    SbusTeleopTestAccess::check_receiver_recovery();
    rclcpp::shutdown();
}
