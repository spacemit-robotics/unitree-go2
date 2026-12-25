#!/usr/bin/env python3
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
#
# SPDX-License-Identifier: Apache-2.0
"""Replay the SpacemiT person-follow test image with synthetic depth, without any robot topics."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import termios
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from unitree_go2.msg import FollowVelocity


def uwb_position(cm, angle):
    frame = bytearray.fromhex("ff ff ff ff 00 25 1c e8 20 01 01 02 00 00 14 3b 00 00 14 3b "
                              "00 00 00 00 00 00 00 00 12 34 0f 4b bb 00 00 00 00")
    frame[20:24] = cm.to_bytes(4, "big")
    frame[24:26] = angle.to_bytes(2, "big", signed=True)
    for byte in frame[:-1]:
        frame[-1] ^= byte
    return frame


def replay(node, executable, models, image):
    # Remap both sides, including status and commands, even if a robot is on this domain.
    prefix = f"/go2_replay_{os.getpid()}/"
    topics = ["uwb", "status", "body_imu", "cmd_vel", "sim/rgb", "sim/depth", "sim/camera_info"]
    # Rotate the optical mount about base Z and shift it to the left.
    yaw = 0.10
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    a, b = (c + s) / 2, (c - s) / 2
    master, slave = os.openpty()
    args = [str(executable), "--ros-args", "-p", f"model_path:={models / 'yolov8n_352x640_no_dfl.q.onnx'}",
            "-p", f"uwb_device:={os.ttyname(slave)}",
            "-p", f"tracker_model_path:={models / 'avtrack_deit_depth6.q.onnx'}",
            "-p", "base_from_left.translation:=[0.28, 0.12, 0.12]",
            "-p", f"base_from_left.quaternion_xyzw:={[-a, b, -b, a]}",
            "-r", f"/go2/status:={prefix}mode", "-p", "use_sim_time:=true", "-r", f"/clock:={prefix}clock"]
    for topic in topics:
        original = "/go2/" if topic == "body_imu" else "/go2/person_follow/"
        args.extend(["-r", f"{original}{topic}:={prefix}{topic}"])

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    uwb = node.create_publisher(Bool, prefix + "uwb", qos)
    mode = node.create_publisher(String, prefix + "mode", qos)
    clock = node.create_publisher(Clock, prefix + "clock", 1)
    rgb_pub = node.create_publisher(Image, prefix + "sim/rgb", 2)
    depth_pub = node.create_publisher(Image, prefix + "sim/depth", 2)
    info_pub = node.create_publisher(CameraInfo, prefix + "sim/camera_info", 2)
    states, velocities = [], []
    session = 0

    def velocity(message):
        twist = message.twist
        if twist.linear.x or twist.linear.y or twist.angular.z:
            assert message.start_ns == session
            sent = Time.from_msg(message.header.stamp).nanoseconds
            assert session <= message.observation_ns <= sent
            assert 0 < sent - message.observation_ns <= 250_000_000
        velocities.append((twist.linear.x, twist.linear.y, twist.angular.z))

    node.create_subscription(FollowVelocity, prefix + "cmd_vel", velocity, qos_profile_sensor_data)
    node.create_subscription(String, prefix + "status", lambda msg: states.append(json.loads(msg.data)), 1)
    pixels = cv2.cvtColor(cv2.resize(image, (384, 288)), cv2.COLOR_BGR2RGB)
    rgb = Image(width=384, height=288, encoding="rgb8", step=1152, data=pixels.tobytes())
    depth = Image(width=384, height=288, encoding="32FC1", step=1536,
                  data=np.full((288, 384), 2.5, np.float32).tobytes())
    info = CameraInfo(width=384, height=288, k=[270., 0., 192., 0., 270., 144., 0., 0., 1.])

    # Drive the same 40 ms command ticks even on hosts where inference takes
    # longer than the vision watchdog. Advance time only after processing RGB.
    stamp_ns = 1_000_000_000

    def wait_for(condition, timeout):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            if child.poll() is not None:
                raise RuntimeError(f"follower exited with {child.returncode}")
            rclpy.spin_once(node, timeout_sec=.01)
        return condition()

    def run(seconds, start, send_frames=True, send_depth=True, packet=None):
        nonlocal stamp_ns
        velocities.clear()
        states.clear()
        end = stamp_ns + int(seconds * 1e9)
        while stamp_ns < end:
            if start is not None:
                mode.publish(String(data=json.dumps({
                    "person_follow_enabled": start > 0, "person_follow_preview": True, "person_follow_start_ns": start,
                })))
            if packet:
                os.write(master, packet)
            if send_frames:
                rgb.header.stamp = depth.header.stamp = info.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
                if send_depth:
                    depth_pub.publish(depth)
                info_pub.publish(info)
                rgb_pub.publish(rgb)
                received = wait_for(lambda: states and states[-1]["stamp_ns"] == stamp_ns, 2)
                # The first frame can arrive before camera_info during discovery.
                assert received or not states and start == 0, f"missing RGB result at {stamp_ns}"
            for _ in range(3):
                stamp_ns += 40_000_000
                count = len(velocities)
                clock.publish(Clock(clock=Time(nanoseconds=stamp_ns).to_msg()))
                assert wait_for(lambda: len(velocities) > count, 1), f"missing command at {stamp_ns}"
        assert len(velocities) >= 3, "no command stream"

    child = subprocess.Popen(args)
    try:
        publishers = (clock, mode, uwb, rgb_pub, depth_pub, info_pub)
        assert wait_for(lambda: all(pub.get_subscription_count() for pub in publishers), 20), "discovery timed out"
        clock.publish(Clock(clock=Time(nanoseconds=stamp_ns).to_msg()))
        run(1.2, 0)
        # In test.jpg the kite hides the middle person's legs. CPU and K3
        # can select different boxes for this person after suppression.
        left, right = [0, 88, 66, 182], [177, 94, 66, 194]
        middle_boxes = ([87, 39, 78, 159], [87, 40, 89, 244])
        previews = [sorted(b["box"] for b in s["boxes"]) for s in states if s["boxes"]]
        assert previews, "missing preview or detections"
        assert any(len(boxes) == 3 and np.allclose(boxes, [left, middle, right], atol=10)
                   for boxes in previews for middle in middle_boxes), f"unexpected depth-frame boxes: {previews[-1]}"
        assert not any(map(any, velocities)), "nonzero preview command"
        session = stamp_ns
        run(2, session)
        assert any(s["locked"] and s["avtrack"] for s in states), f"tracking failed: {states[-1:]}"
        for state in states:
            if not state["locked"]:
                continue
            box = next(box for box in state["boxes"] if box["locked"])
            x, _, width, _ = box["roi"]
            z = box["meters"]
            left = (192 - x - width / 2) * z / 270
            bx = 0.28 + math.cos(yaw) * z - math.sin(yaw) * left
            by = 0.12 + math.sin(yaw) * z + math.cos(yaw) * left
            assert abs(state["yaw_rad"] - math.atan2(by, bx)) < 1e-5
        assert any(v[2] > 0 for v in velocities), "missing steering toward the body-frame target"
        assert any(v[0] > 0 for v in velocities), "no forward command"
        assert any(s["local_avoid"] and s["depth_fresh"] for s in states), "front depth unavailable"
        # Keep the target visible, but place a close wall below all three torso samples.
        clear = bytes(depth.data)
        # Remove depth from every torso but keep the front view and the visual track.
        missing = np.full((288, 384), 2.5, np.float32)
        for box in states[-1]["boxes"]:
            x, y, w, h = box["roi"]
            missing[y:y + h, x:x + w] = 0
        depth.data = missing.tobytes()
        assert not states[-1]["uwb_ready"]
        original = termios.tcgetattr(slave)
        uwb.publish(Bool(data=True))
        assert wait_for(lambda: termios.tcgetattr(slave)[4] == termios.B115200, 2)
        run(.12, session, packet=uwb_position(455, 179))
        assert states[0]["uwb_active"] and states[0]["body_range_m"] == 4.75, states[0]
        assert not states[0]["people_with_depth"] and states[0]["avtrack"]
        assert [(b["range_source"], b["meters"]) for b in states[0]["boxes"] if b["locked"]] == [("uwb", 4.75)]
        assert all(b["range_source"] == "none" for b in states[0]["boxes"] if not b["locked"])
        assert all(b["meters"] == 0 for b in states[0]["boxes"] if not b["locked"])
        assert any(v[0] > 0 for v in velocities), "no forward command during distant UWB fallback"
        bearing = states[0]["yaw_rad"]
        run(.12, session, packet=uwb_position(320, -179))
        assert math.isclose(states[0]["body_range_m"], 3.4) and abs(states[0]["yaw_rad"] - bearing) < 1e-6
        run(.12, session, packet=uwb_position(70, 0))
        assert math.isclose(states[0]["body_range_m"], .9) and all(v[0] <= 0 for v in velocities)
        depth.data = clear
        run(.12, session, packet=uwb_position(602, 0))
        assert states[0]["locked"] and not states[0]["uwb_active"] and states[0]["body_range_m"] < 3
        assert [b["range_source"] for b in states[0]["boxes"] if b["locked"]] == ["depth"]
        # Front obstacles and the depth watchdog retain priority during fallback.
        missing[201:, :] = .26
        depth.data = missing.tobytes()
        run(1.2, session, packet=uwb_position(475, 10))
        assert states[-1]["uwb_active"] and all(v[0] <= 0 for v in velocities[-3:])
        run(.72, session, send_depth=False, packet=uwb_position(475, 10))
        assert not states[-1]["locked"] and not any(map(any, velocities[-3:]))
        corrupt = uwb_position(735, 0)
        corrupt[-1] ^= 1
        run(.72, session, packet=corrupt)
        assert not states[-1]["uwb_ready"] and not states[-1]["locked"]
        run(.36, session, packet=uwb_position(455, 0))
        assert states[-1]["uwb_active"]
        uwb.publish(Bool(data=False))
        assert wait_for(lambda: termios.tcgetattr(slave) == original, 2)
        run(.12, session)
        assert not states[-1]["uwb_active"] and not states[-1]["locked"]
        depth.data = clear
        run(1.2, session)
        print("PASS: immediate stereo/UWB switches, camera bearing, front wall, stale depth, checksum, off")
        wall = np.full((288, 384), 2.5, np.float32)
        wall[201:, :] = 0.26
        depth.data = wall.tobytes()
        run(1.5, session)
        assert any(s["locked"] and s["detour"] != "clear" for s in states), "missed front wall"
        assert all(v[0] <= 0 for v in velocities[-3:]), "advanced into wall"
        depth.data = clear
        run(1.5, session)
        assert any(v[0] > 0 for v in velocities), "no motion after wall cleared"
        run(1.2, session, send_depth=False)
        assert len(states) >= 3 and states[-1]["boxes"], "video detection stalled with depth"
        assert not states[-1]["locked"] and not any(map(any, velocities[-3:])), "depth timeout failed"
        run(2, session)
        assert any(v[0] > 0 for v in velocities), "no motion after depth recovery"
        run(1, session, send_frames=False)
        assert not any(map(any, velocities[-3:])), "image timeout failed"
        run(2, session)
        assert any(v[0] > 0 for v in velocities), "did not reacquire"
        run(1.3, None)
        assert not any(map(any, velocities[-3:])), "status timeout failed"
        print("PASS: detection, AVTrack, front wall, recovery, depth/frame/status timeout, reacquisition")
    finally:
        os.close(slave)
        os.close(master)
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path, help="Installed person_follow_sim_node")
    parser.add_argument("models", type=Path, help="Directory populated by download_models_go2.py --follow")
    parser.add_argument("image", help="ros2_person_follow/person_follow/person_follow_cv/data/test.jpg")
    args = parser.parse_args()
    image = cv2.imread(args.image)
    if image is None:
        parser.error("cannot read test image")
    rclpy.init(args=[])
    node = rclpy.create_node("go2_follow_replay")
    try:
        replay(node, args.executable.resolve(), args.models.resolve(), image)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
