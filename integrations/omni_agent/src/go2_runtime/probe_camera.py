# SPDX-License-Identifier: Apache-2.0
"""Explicit one-shot check of the live ROS snapshot service. Never opens a camera or writes an image."""
import io
import sys
import time

from . import config
from .go2 import ros
from .camera.backend import CameraUnavailable
from .camera.snapshot import SnapshotCamera
from .camera.worker import frame_problem


def probe(camera, timeout_s):
    from PIL import Image

    if not camera.client.wait_for_service(timeout_sec=3.0):
        raise CameraUnavailable(camera.unavailable_reason() or "Snapshot service discovery timed out")
    started = time.monotonic_ns()
    frame = camera.capture("front", timeout_s)
    problem = frame_problem(frame)
    if problem:
        raise CameraUnavailable(problem)
    if frame.clock_domain != "monotonic" or not started <= frame.stamp_ns <= time.monotonic_ns():
        raise CameraUnavailable("Snapshot is not a new frame on the local monotonic clock")
    with Image.open(io.BytesIO(frame.jpeg), formats=["JPEG"]) as image:
        image.load()
        print(f"Snapshot OK: {camera.service} domain={camera.domain_id} JPEG {image.width}x{image.height}")


def main(path):
    import rclpy

    cfg = config.load(path)
    if cfg.camera.backend != "snapshot":
        raise ValueError("camera.backend must be snapshot")
    ros.init(cfg.ros_domain_id)
    try:
        camera = SnapshotCamera(cfg.camera.service, domain_id=cfg.camera.ros_domain_id,
                                node_name="go2_snapshot_probe")
        try:
            probe(camera, cfg.camera.timeout_s)
        finally:
            camera.close()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        main(sys.argv[1])
    except (CameraUnavailable, OSError, ValueError) as error:
        sys.exit(f"Snapshot check failed: {error}")
