"""The opt-in probe uses only the snapshot service, with no image saved."""
import io
import unittest
from unittest import mock

from PIL import Image

from go2_runtime.camera.backend import CameraUnavailable, Frame
from go2_runtime.probe_camera import probe


class ProbeTest(unittest.TestCase):
    def setUp(self):
        self.camera = mock.Mock(service="/snapshot", domain_id=10)
        self.camera.client.wait_for_service.return_value = True
        image = io.BytesIO()
        Image.new("RGB", (8, 8)).save(image, "JPEG")
        self.jpeg = image.getvalue()

    def test_missing_service_reports_the_actual_domain(self):
        self.camera.client.wait_for_service.return_value = False
        self.camera.unavailable_reason.return_value = "missing on domain 10"
        with self.assertRaisesRegex(CameraUnavailable, "domain 10"):
            probe(self.camera, 2)
        self.camera.capture.assert_not_called()

    def test_new_frame_decodes_without_storage(self):
        self.camera.capture.return_value = Frame(self.jpeg, 10, "monotonic")
        with mock.patch("time.monotonic_ns", side_effect=[9, 12]), mock.patch("builtins.print") as output:
            probe(self.camera, 2)
        self.camera.capture.assert_called_once_with("front", 2)
        output.assert_called_once_with("Snapshot OK: /snapshot domain=10 JPEG 8x8")

    def test_invalid_or_stale_frame_is_rejected(self):
        for stamp, jpeg in ((8, self.jpeg), (13, self.jpeg), (10, b"bad"), (10, b"\xff\xd8bad\xff\xd9")):
            self.camera.capture.return_value = Frame(jpeg, stamp, "monotonic")
            with self.subTest(stamp=stamp), mock.patch("time.monotonic_ns", side_effect=[9, 12]), \
                    self.assertRaises((OSError, CameraUnavailable)):
                probe(self.camera, 2)
