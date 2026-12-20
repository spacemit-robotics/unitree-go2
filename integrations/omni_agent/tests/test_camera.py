"""取图（contracts/body「取图」）：帧文件、一次只取一张、时限、查帧、快照节点的回复，以及信封层上的 camera.*。"""

import asyncio
import base64
import fcntl
import json
import os
import shutil
import stat
import subprocess
import tempfile
import threading
import time
import unittest
from unittest import mock

from go2_runtime import app
from go2_runtime.camera.backend import CameraError, CameraUnavailable, Frame, View
from go2_runtime.camera.direct import DirectCamera, OwnerSwitchCamera, ffmpeg_command, owner_problem
from go2_runtime.camera.fake import TINY_JPEG, FakeCamera, numbered_jpeg
from go2_runtime.camera.frames import FrameStore
from go2_runtime.camera.snapshot import parse_reply
from go2_runtime.camera.worker import CameraWorker
from go2_runtime.config import parse

from test_server import Client, ServerCase


class Dir(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.dir, True)


class FrameStoreTest(Dir):
    def test_keeps_only_the_newest(self):
        store = FrameStore(self.dir, keep=2)
        paths = [store.write("front", numbered_jpeg(i)) for i in range(3)]
        self.assertFalse(os.path.exists(paths[0]))
        self.assertEqual(store.files(), paths[1:])
        with open(paths[2], "rb") as f:
            self.assertEqual(f.read(), numbered_jpeg(2))
        self.assertEqual(stat.S_IMODE(os.stat(paths[2]).st_mode), 0o640)
        self.assertEqual(sorted(os.listdir(self.dir)), sorted(os.path.basename(p) for p in paths[1:]))   # 没有临时文件

    def test_adopts_the_last_run_and_leaves_other_files(self):
        old = FrameStore(self.dir, keep=10)
        left = [old.write("front", numbered_jpeg(i)) for i in range(3)]
        mine_tmp = os.path.join(self.dir, "." + os.path.basename(left[0]) + ".tmp")
        open(mine_tmp, "wb").close()                                    # 上次没改完名的
        other = os.path.join(self.dir, "notes.txt")
        open(other, "w").close()
        store = FrameStore(self.dir, keep=2)
        store.prepare()
        self.assertEqual(store.files(), left[1:], "上次的按先后接上、删到 keep 张")
        self.assertFalse(os.path.exists(mine_tmp))
        self.assertTrue(os.path.exists(other), "名字不像我们的不动")
        new = store.write("front", numbered_jpeg(9))
        self.assertEqual(store.files(), [left[2], new])
        self.assertNotEqual(os.path.basename(new).split("-")[2], os.path.basename(left[2]).split("-")[2])

    def test_brain_may_delete_frames(self):
        store = FrameStore(self.dir, keep=1)
        first = store.write("front", numbered_jpeg(1))
        os.unlink(first)                                                 # 大脑拷走后删了
        store.write("front", numbered_jpeg(2))
        self.assertEqual(len(store.files()), 1)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class WorkerCase(Dir):
    def worker(self, backend=None, timeout_s=1.5, keep=5):
        self.fake = backend or FakeCamera()
        w = CameraWorker(self.fake, FrameStore(self.dir, keep), timeout_s)
        self.addCleanup(w.close)
        self.addCleanup(getattr(self.fake, "close", lambda: None))
        return w

    def wait(self, future, timeout=5):
        try:
            return future.result(timeout), None
        except CameraError as e:
            return None, e


class WorkerTest(WorkerCase):
    def test_capture_writes_a_file_reference(self):
        w = self.worker()
        self.assertEqual(w.views(), [{"view_id": "front", "label": "前方"}])
        before = time.monotonic_ns()
        data, err = self.wait(w.begin(["front"]))
        self.assertIsNone(err)
        [f] = data["frames"]
        self.assertEqual((f["view_id"], f["image"]["kind"], f["clock_domain"]), ("front", "file", "monotonic"))
        self.assertTrue(os.path.isabs(f["image"]["path"]))
        with open(f["image"]["path"], "rb") as fh:
            self.assertEqual(fh.read()[:2], b"\xff\xd8")
        self.assertGreaterEqual(f["stamp_ns"], before)
        self.assertEqual(w.state(), {"backend": "fake", "capturing": False, "captured": 1, "last_problem": None})

    def test_bad_requests(self):
        w = self.worker()
        for view_ids, code in ((None, "bad_request"), ([], "bad_request"), (["front", "front"], "bad_request"),
                               ([1], "bad_request"), (["back"], "unsupported")):
            with self.subTest(view_ids=view_ids), self.assertRaises(CameraError) as e:
                w.begin(view_ids)
            self.assertEqual(e.exception.code, code)
        self.assertEqual(self.fake.calls, 0)

    def test_one_at_a_time_and_a_hung_backend(self):
        """上一张还在取回 busy；卡过时限回 not_ready，直到后端返回；后端返回后照常能取。"""
        w = self.worker(timeout_s=0.5)
        self.fake.inject("hang")
        first = w.begin(["front"])
        with self.assertRaises(CameraError) as e:
            w.begin(["front"])
        self.assertEqual(e.exception.code, "busy")
        time.sleep(0.6)
        with self.assertRaises(CameraError) as e:
            w.begin(["front"])
        self.assertEqual(e.exception.code, "not_ready")
        self.assertIn("卡在", e.exception.message)
        self.fake.inject("hang", False)
        _, err = self.wait(first)
        self.assertEqual(err.code, "not_ready", "过了时限才回来的帧不要")
        data, err = self.wait(w.begin(["front"]))
        self.assertIsNone(err)
        self.assertEqual(len(os.listdir(self.dir)), 1, "过时的那张没写文件")

    def test_backend_faults_are_not_ready(self):
        w = self.worker(timeout_s=0.6)
        for fault, words in (("not_ready", "假相机没就绪"), ("timeout", "等不到新帧")):
            with self.subTest(fault=fault):
                self.fake.inject(fault)
                _, err = self.wait(w.begin(["front"]))
                self.fake.inject(fault, False)
                self.assertEqual((err.code, words in err.message), ("not_ready", True), err.message)
        self.assertEqual(w.state()["last_problem"], err.message)

    def test_repeated_frames_are_refused(self):
        """相机重启后即使时间戳更新，也应拒绝循环的旧画面。"""
        w = self.worker()
        self.assertIsNone(self.wait(w.begin(["front"]))[1])
        self.fake.inject("repeat")
        _, err = self.wait(w.begin(["front"]))
        self.assertEqual(err.code, "not_ready")
        self.assertIn("重复", err.message)
        self.fake.inject("repeat", False)
        self.assertIsNone(self.wait(w.begin(["front"]))[1])

    def test_frames_are_checked(self):
        now = time.monotonic_ns()
        cases = ((Frame(b"not a jpeg", now, "monotonic"), "JPEG"),
                 (Frame(TINY_JPEG, now - 5_000_000_000, "monotonic"), "旧帧"),
                 (Frame(TINY_JPEG, now, ""), "clock_domain"),
                 ("frame", "不是 Frame"))
        for frame, words in cases:
            with self.subTest(words=words):
                backend = mock.Mock(name="backend", views=lambda: [View("front", "前方")],
                                    unavailable_reason=lambda: None)
                backend.name = "mock"
                backend.capture.return_value = frame
                w = self.worker(backend)
                _, err = self.wait(w.begin(["front"]))
                self.assertEqual(err.code, "not_ready")
                self.assertIn(words, err.message)

    def test_backend_errors_do_not_stop_the_thread(self):
        backend = mock.Mock(views=lambda: [View("front", "前方")], unavailable_reason=lambda: None)
        backend.name = "mock"
        backend.capture.side_effect = [RuntimeError("boom"), CameraUnavailable("不在"),
                                       Frame(TINY_JPEG, time.monotonic_ns(), "monotonic")]
        w = self.worker(backend)
        with self.assertLogs("go2_runtime.camera.worker", "WARNING"):
            self.assertIn("boom", self.wait(w.begin(["front"]))[1].message)
            self.assertEqual(self.wait(w.begin(["front"]))[1].message, "不在")
        self.assertIsNone(self.wait(w.begin(["front"]))[1])

    def test_unwritable_frames_dir_is_internal(self):
        blocker = os.path.join(self.dir, "file")
        open(blocker, "w").close()
        fake = FakeCamera()
        with self.assertLogs("go2_runtime.camera.worker", "WARNING"):
            w = CameraWorker(fake, FrameStore(os.path.join(blocker, "frames"), 5), 1.5)
            self.addCleanup(w.close)
            _, err = self.wait(w.begin(["front"]))
        self.assertEqual(err.code, "internal")

    def test_bad_views_are_refused(self):
        for views in ([View("front cam", "前方")], [View("front", "前方"), View("front", "前")]):
            backend = mock.Mock(views=lambda v=views: v)
            with self.subTest(views=views), self.assertRaisesRegex(ValueError, "视角"):
                CameraWorker(backend, FrameStore(self.dir, 5), 1.5)


def reply(frames=None, **more):
    image = {"view_id": "front", "mime_type": "image/jpeg", "data_base64": base64.b64encode(TINY_JPEG).decode(),
             "captured_at": {"time_ns": 123, "clock_id": "host_monotonic_receive", "epoch": "1-2"}}
    return json.dumps({"frames": [image] if frames is None else frames, **more})


class SnapshotReplyTest(unittest.TestCase):
    """快照节点（native/left_snapshot）的 Trigger 回复。"""

    def test_frame(self):
        self.assertEqual(parse_reply(True, reply(), "front"), Frame(TINY_JPEG, 123, "monotonic"))

    def test_refusals(self):
        bad_b64 = json.loads(reply())["frames"][0] | {"data_base64": "@@@"}
        other_clock = json.loads(reply())["frames"][0] | {"captured_at": {"time_ns": 1, "clock_id": "exposure"}}
        png = json.loads(reply())["frames"][0] | {"mime_type": "image/png"}
        for success, message, words in (
                (False, '{"error":"camera_frame_timeout"}', "650 ms"),
                (False, '{"error":"import_failed"}', "MPP"),
                (False, '{"error":"weird"}', "weird"),
                (True, "not json", "不是 JSON"),
                (True, "[]", "JSON 对象"),
                (True, "{}", "frames"),
                (True, reply([]), "视角 front"),
                (True, json.dumps({"frames": [bad_b64]}), "解不开"),
                (True, json.dumps({"frames": [other_clock]}), "exposure"),
                (True, json.dumps({"frames": [png]}), "JPEG")):
            with self.subTest(message=message), self.assertRaisesRegex(CameraUnavailable, words):
                parse_reply(success, message, "front")


class CameraConfigTest(unittest.TestCase):
    def test_defaults_and_fields(self):
        c = parse({"socket": "s"}).camera
        self.assertEqual((c.backend, c.service, c.ros_domain_id, c.frames_dir, c.keep, c.timeout_s),
                         ("none", "/go2_runtime/camera/snapshot", None, "/run/unitree-go2-agent/frames", 50, 1.5))
        c = parse({"socket": "s", "camera": {"backend": "snapshot", "ros_domain_id": 98, "keep": 10,
                                             "timeout_s": 2}}).camera
        self.assertEqual((c.backend, c.ros_domain_id, c.keep, c.timeout_s), ("snapshot", 98, 10, 2.0))

    def test_rejections(self):
        for raw, words in (([], "对象"), ({"backend": "v4l2"}, "camera.backend"), ({"service": "a b"}, "service"),
                           ({"ros_domain_id": 300}, "ros_domain_id"), ({"ros_domain_id": True}, "ros_domain_id"),
                           ({"frames_dir": ""}, "frames_dir"), ({"keep": 0}, "keep"), ({"keep": 2.5}, "keep"),
                           ({"timeout_s": 0.1}, "timeout_s"), ({"timeout_s": None}, "timeout_s"),
                           ({"fps": 30}, "不认识的项：fps")):
            with self.subTest(raw=raw), self.assertRaisesRegex(ValueError, words):
                parse({"socket": "s", "camera": raw})

    def test_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            fake = parse({"socket": "s", "state_dir": f"{tmp}/go2", "camera": {"backend": "fake"}})
            self.assertEqual(app.check(fake, test_mode=True), [])
            with mock.patch.object(app.importlib, "import_module"):
                self.assertIn("--test-mode", "".join(app.check(fake, test_mode=False)))
            with self.assertRaisesRegex(ValueError, "生产模式"):
                app.build_camera(fake, test_mode=False)
            snapshot = parse({"socket": "s", "state_dir": f"{tmp}/go2", "camera": {"backend": "snapshot"}})
            self.assertIn("测试模式用", "".join(app.check(snapshot, test_mode=True)))
            real = app.importlib.import_module

            def no_std_srvs(name, *a, **kw):
                if name == "std_srvs.srv":
                    raise ModuleNotFoundError("No module named 'std_srvs'")
                return real("json") if name in dict(app.ROS_MODULES) else real(name, *a, **kw)

            with mock.patch.object(app.importlib, "import_module", no_std_srvs):
                self.assertIn("std_srvs", "".join(app.check(snapshot, test_mode=False)))


class Ran:
    """假的 subprocess.run：systemctl 回 owner 的状态，ffmpeg 回一张图；记下跑过的命令。"""

    def __init__(self, owner="inactive", jpeg=TINY_JPEG, code=0, stderr=b""):
        self.owner, self.jpeg, self.code, self.stderr = owner, jpeg, code, stderr
        self.commands: list[list[str]] = []

    def __call__(self, cmd, **kw):
        self.commands.append(list(cmd))
        if cmd[0] == "systemctl":
            if isinstance(self.owner, Exception):
                raise self.owner
            if self.owner is None:
                return mock.Mock(returncode=1, stdout="")
            return mock.Mock(returncode=0, stdout=self.owner + "\n")
        if isinstance(self.code, Exception):
            raise self.code
        return mock.Mock(returncode=self.code, stdout=self.jpeg if self.code == 0 else b"", stderr=self.stderr)

    @property
    def opened(self) -> bool:
        return any(c[0] == "ffmpeg" for c in self.commands)


class DirectCameraTest(Dir):
    """相机的所有者（导航）没在跑时自己开相机取一张；在跑、正在起、问不到都不碰设备（ADR-0003 第 5 条补充）。"""

    def spec(self, **more):
        raw = {"device": "/dev/v4l/by-id/cam", "lock": f"{self.dir}/camera-direct.lock", **more}
        return parse({"socket": "s", "camera": {"backend": "snapshot", "owner_unit": "navigation.service",
                                                "direct": raw}}).camera.direct

    def camera(self, ran, **more):
        return DirectCamera(self.spec(**more), "navigation.service", run=ran)

    def test_grabs_one_frame_when_the_owner_is_not_running(self):
        for state in ("inactive", "failed"):
            with self.subTest(state=state):
                ran = Ran(owner=state)
                before = time.monotonic_ns()
                frame = self.camera(ran).capture("front", 3.8)
                self.assertEqual((frame.jpeg, frame.clock_domain), (TINY_JPEG, "monotonic"))
                self.assertTrue(before <= frame.stamp_ns <= time.monotonic_ns())
                self.assertEqual([c[0] for c in ran.commands], ["systemctl", "ffmpeg"])   # 先问所有者，再开相机
                self.assertIn("navigation.service", ran.commands[0])
                cmd = " ".join(ran.commands[1])
                # 导航 camera-live.json 的 left：从 4000×1200 里裁 x=2080 起 1920×1200，出 640×400；只取 1 帧
                self.assertIn(
                    "-f v4l2 -input_format mjpeg -video_size 4000x1200 -framerate 30 -i /dev/v4l/by-id/cam", cmd
                )
                self.assertIn("-frames:v 1 -vf crop=1920:1200:2080:0,scale=640:400", cmd)

    def test_never_opens_the_device_while_the_owner_runs_or_cannot_be_asked(self):
        cases = (("active", "在跑"), ("activating", "在跑"), ("deactivating", "在跑"), ("reloading", "在跑"),
                 (None, "问不到"), ("", "问不到"), (FileNotFoundError("systemctl"), "问不到"),
                 (subprocess.TimeoutExpired("systemctl", 1.0), "问不到"))
        for owner, words in cases:
            with self.subTest(owner=owner):
                ran = Ran(owner=owner)
                with self.assertRaisesRegex(CameraUnavailable, words):
                    self.camera(ran).capture("front", 3.8)
                self.assertFalse(ran.opened)

    def test_waits_out_the_navigation_start_script_holding_the_lock(self):
        """起导航的脚本先拿锁再起导航（navup.sh 的 flock）：它拿着的时候不开相机，连所有者都不用问。"""
        ran = Ran()
        camera = self.camera(ran)
        holder = os.open(camera.spec.lock, os.O_RDONLY | os.O_CREAT, 0o644)
        try:
            fcntl.flock(holder, fcntl.LOCK_EX)
            with self.assertRaisesRegex(CameraUnavailable, "导航正在起"):
                camera.capture("front", 3.8)
            self.assertEqual(ran.commands, [])
        finally:
            os.close(holder)
        self.assertEqual(camera.capture("front", 3.8).jpeg, TINY_JPEG)      # 脚本放了锁就能取
        self.assertEqual(camera.capture("front", 3.8).jpeg, TINY_JPEG)      # 自己取完也放了锁

    def test_failures_say_what_went_wrong(self):
        dev = "/dev/v4l/by-id/cam"
        cases = ((Ran(code=1, stderr=b"[video4linux2] ioctl(VIDIOC_REQBUFS): Device or resource busy\n"), "占着"),
                 (Ran(code=243, stderr=f"Cannot open video device {dev}: Permission denied\n".encode()), "video 组"),
                 (Ran(code=1, stderr=f"Cannot open video device {dev}: No such file or directory\n".encode()), "不在"),
                 (Ran(code=1, stderr=b"first line\nUnknown input format\n"), "退出码 1.*Unknown input format"),
                 (Ran(jpeg=b""), "没交出图"),
                 (Ran(code=subprocess.TimeoutExpired("ffmpeg", 3.7)), "没取完"),
                 (Ran(code=FileNotFoundError("ffmpeg")), "起不了 ffmpeg"))
        for ran, words in cases:
            with self.subTest(words=words), self.assertRaisesRegex(CameraUnavailable, words):
                self.camera(ran).capture("front", 3.8)
        ran = Ran()
        with self.assertRaisesRegex(CameraUnavailable, "时限"):
            self.camera(ran).capture("front", 0.05)                          # 不够开一次相机：不开
        self.assertFalse(ran.opened)

    def test_real_process_is_killed_at_the_deadline_and_the_lock_is_released(self):
        """真起一个进程（PATH 里放一个假的 ffmpeg）：正常的交回图；到时限没取完的被杀掉，不留着占相机。"""
        bindir = os.path.join(self.dir, "bin")
        os.mkdir(bindir)
        script, pidfile = os.path.join(bindir, "ffmpeg"), os.path.join(self.dir, "pid")
        with open(os.path.join(self.dir, "frame.jpg"), "wb") as f:
            f.write(TINY_JPEG)

        def fake(body):
            with open(script, "w") as f:
                f.write(f"#!/bin/sh\necho $$ > {pidfile}\n{body}\n")
            os.chmod(script, 0o755)

        def run(cmd, **kw):   # systemctl 用假的（Mac 上没有），ffmpeg 真起进程
            return Ran()(cmd, **kw) if cmd[0] == "systemctl" else subprocess.run(cmd, **kw)

        camera = DirectCamera(self.spec(), "navigation.service", run=run)
        with mock.patch.dict(os.environ, {"PATH": bindir + os.pathsep + os.environ["PATH"]}):
            fake(f"cat {self.dir}/frame.jpg")
            self.assertEqual(camera.capture("front", 3.0).jpeg, TINY_JPEG)
            fake("exec sleep 30")
            started = time.monotonic()
            with self.assertRaisesRegex(CameraUnavailable, "没取完"):
                camera.capture("front", 0.6)
            self.assertLess(time.monotonic() - started, 2.0)
            with open(pidfile) as f:
                pid = int(f.read())
            with self.assertRaises(ProcessLookupError):
                os.kill(pid, 0)                                             # 进程没了，设备也就放开了
            fake(f"cat {self.dir}/frame.jpg")
            self.assertEqual(camera.capture("front", 3.0).jpeg, TINY_JPEG)   # 锁没被上一次留住

    def test_unavailable_without_ffmpeg_or_device(self):
        camera = self.camera(Ran(), device=f"{self.dir}/no-such-device")
        with mock.patch.object(shutil, "which", return_value="/usr/bin/ffmpeg"):
            self.assertIn("不在", camera.unavailable_reason())
            open(camera.spec.device, "w").close()
            self.assertIsNone(camera.unavailable_reason())
        with mock.patch.object(shutil, "which", return_value=None):
            self.assertIn("ffmpeg", camera.unavailable_reason())

    def test_owner_problem(self):
        self.assertIsNone(owner_problem("navigation.service", Ran(owner="inactive")))
        self.assertIn("navigation.service 在跑（active）", owner_problem("navigation.service", Ran(owner="active")))


class OwnerSwitchTest(Dir):
    """所有者在跑：从它的帧里取（快照节点那一路）；没在跑：自己开相机。每取一张重新问一次。"""

    def make(self, owner):
        self.owned, self.ran = FakeCamera(), Ran()
        self.owner = {"problem": owner, "asked": 0}

        def ask():
            self.owner["asked"] += 1
            return self.owner["problem"]

        spec = parse({"socket": "s", "camera": {"backend": "snapshot", "owner_unit": "navigation.service", "direct": {
            "device": "/dev/v4l/by-id/cam", "lock": f"{self.dir}/lock"}}}).camera.direct
        self.direct = DirectCamera(spec, "navigation.service", run=self.ran)
        return OwnerSwitchCamera(self.owned, self.direct, ask)

    def test_follows_the_owner(self):
        camera = self.make("navigation.service 在跑（active），相机归它")
        self.assertEqual((camera.name, [v.view_id for v in camera.views()]), ("fake+direct", ["front"]))
        with mock.patch.object(shutil, "which", return_value="/usr/bin/ffmpeg"), \
                mock.patch.object(os.path, "exists", return_value=True):
            self.assertIsNone(camera.unavailable_reason())
            first = camera.capture("front", 3.8)
            self.assertEqual((self.owned.captures, self.ran.commands, self.owner["asked"]), (1, [], 1))   # 没碰设备
            self.owner["problem"] = None                                     # 导航停了
            self.assertIsNone(camera.unavailable_reason())
            second = camera.capture("front", 3.8)
            self.assertEqual((self.owned.captures, self.ran.opened, self.owner["asked"]), (1, True, 2))
            self.assertEqual((second.jpeg, second.clock_domain), (TINY_JPEG, "monotonic"))
            self.assertNotEqual(first.jpeg, second.jpeg)
            self.owner["problem"] = "navigation.service 在跑（activating），相机归它"   # 导航又起了
            self.ran.commands.clear()
            self.assertIsNone(camera.unavailable_reason())
            camera.capture("front", 3.8)
            self.assertEqual((self.owned.captures, self.ran.commands), (2, []))

    def test_owner_running_without_its_frames_is_reported_not_worked_around(self):
        """导航在跑但快照节点没起：照实说，不去开导航正用着的相机。"""
        camera = self.make("navigation.service 在跑（active），相机归它")
        self.owned.inject("not_ready", True)
        self.assertIsNotNone(camera.unavailable_reason())
        self.assertEqual(self.ran.commands, [])

    def test_owned_source_keeps_its_short_deadline(self):
        camera = self.make("在跑")
        seen = []
        self.owned.capture = lambda view_id, timeout_s: seen.append(timeout_s) or Frame(TINY_JPEG, 1, "monotonic")
        camera.unavailable_reason()
        camera.capture("front", 3.8)
        self.assertEqual(seen, [1.3])

    def test_worker_serves_a_direct_frame(self):
        camera = self.make(None)
        store = FrameStore(os.path.join(self.dir, "frames"), 5)
        with mock.patch.object(shutil, "which", return_value="/usr/bin/ffmpeg"), \
                mock.patch.object(os.path, "exists", return_value=True):
            worker = CameraWorker(camera, store, 4.0)
            try:
                data = worker.begin(["front"]).result(3)
            finally:
                worker.close()
        frame = data["frames"][0]
        self.assertEqual((frame["view_id"], frame["clock_domain"]), ("front", "monotonic"))
        with open(frame["image"]["path"], "rb") as f:
            self.assertEqual(f.read(), TINY_JPEG)
        self.assertEqual(worker.state()["backend"], "fake+direct")


class DirectConfigTest(unittest.TestCase):
    BASE = {"backend": "snapshot", "owner_unit": "navigation.service"}

    def test_defaults_are_the_go2_stereo_camera_and_navigations_left_view(self):
        c = parse({"socket": "s", "camera": {**self.BASE, "direct": {"device": "/dev/video1"}}}).camera
        d = c.direct
        self.assertEqual((c.owner_unit, c.timeout_s), ("navigation.service", 4.0))   # 开一次相机约 2 s：时限跟着放长
        self.assertEqual((d.device, d.input_format, d.width, d.height, d.fps, d.crop, d.output, d.lock),
                         ("/dev/video1", "mjpeg", 4000, 1200, 30, (2080, 0, 1920, 1200), (640, 400),
                          "/run/unitree-go2-agent/camera-direct.lock"))
        c = parse({"socket": "s", "camera": {**self.BASE, "timeout_s": 5, "direct": {
            "device": "/dev/video1", "crop": [160, 0, 1920, 1200], "output": [320, 200], "fps": 60}}}).camera
        self.assertEqual((c.timeout_s, c.direct.crop, c.direct.output, c.direct.fps),
                         (5.0, (160, 0, 1920, 1200), (320, 200), 60))
        self.assertIsNone(parse({"socket": "s", "camera": self.BASE}).camera.direct)   # 不写 direct：和以前一样
        self.assertEqual(parse({"socket": "s", "camera": self.BASE}).camera.timeout_s, 1.5)

    def test_rejections(self):
        dev = {"device": "/dev/video1"}
        for camera, words in (({"backend": "snapshot", "direct": dev}, "owner_unit"),
                              ({"backend": "fake", "owner_unit": "navigation.service", "direct": dev}, "snapshot"),
                              ({**self.BASE, "owner_unit": "navigation"}, "单元名"),
                              ({**self.BASE, "owner_unit": "a b.service"}, "单元名"),
                              ({**self.BASE, "direct": []}, "对象"),
                              ({**self.BASE, "direct": {}}, "device"),
                              ({**self.BASE, "direct": {"device": "video1"}}, "device"),
                              ({**self.BASE, "direct": {**dev, "lock": "lock"}}, "lock"),
                              ({**self.BASE, "direct": {**dev, "input_format": "-i x"}}, "input_format"),
                              ({**self.BASE, "direct": {**dev, "width": 0}}, "大于 0"),
                              ({**self.BASE, "direct": {**dev, "fps": 2.5}}, "fps"),
                              ({**self.BASE, "direct": {**dev, "crop": [2080, 0, 1920]}}, "crop"),
                              ({**self.BASE, "direct": {**dev, "crop": [2081, 0, 1920, 1200]}}, "超出"),
                              ({**self.BASE, "direct": {**dev, "output": [640, True]}}, "output"),
                              ({**self.BASE, "direct": {**dev, "exposure": 3}}, "不认识的项：exposure"),
                              ({**self.BASE, "timeout_s": 1.5, "direct": dev}, "太短")):
            with self.subTest(camera=camera), self.assertRaisesRegex(ValueError, words):
                parse({"socket": "s", "camera": camera})

    def test_command_takes_its_numbers_from_the_config(self):
        d = parse({"socket": "s", "camera": {**self.BASE, "direct": {
            "device": "/dev/video9", "input_format": "yuyv422", "width": 1280, "height": 480, "fps": 15,
            "crop": [640, 0, 640, 480], "output": [320, 240]}}}).camera.direct
        cmd = " ".join(ffmpeg_command(d))
        self.assertIn("-input_format yuyv422 -video_size 1280x480 -framerate 15 -i /dev/video9", cmd)
        self.assertIn("crop=640:480:640:0,scale=320:240", cmd)

    def test_check_wants_ffmpeg(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = parse({"socket": "s", "state_dir": f"{tmp}/go2", "ros_domain_id": 1,
                            "go2_robot": "demo", "camera": {**self.BASE, "direct": {
                "device": "/dev/video1"}}})
            with mock.patch.object(app.importlib, "import_module"):
                with mock.patch.object(app.shutil, "which", return_value=None):
                    self.assertIn("ffmpeg", "".join(app.check(config, test_mode=False)))
                with mock.patch.object(app.shutil, "which", return_value="/usr/bin/ffmpeg"):
                    self.assertEqual(app.check(config, test_mode=False), [])


class CameraServerTest(ServerCase):
    """信封层：任何连接都能取图，不要租约，锁存时照样能取；总时限在信封层掐。"""

    async def start_camera(self, **camera):
        await self.start(camera={"backend": "fake", "frames_dir": f"{self.dir}/frames", **camera})
        self.fake = self.body.camera.backend

    async def test_observer_captures_without_a_lease_even_when_latched(self):
        await self.start_camera()
        observer = await Client.open(self.raw["socket"])
        self.addCleanup(observer.close)
        await self.brain.cmd("stop", {"reason": "test"})
        r = await observer.cmd("camera.views")
        self.assertEqual(r["data"], {"views": [{"view_id": "front", "label": "前方"}]})
        r = await observer.cmd("camera.capture", {"view_ids": ["front"]})
        self.assertTrue(r["ok"], r)
        path = r["data"]["frames"][0]["image"]["path"]
        self.assertEqual(os.path.dirname(path), f"{self.dir}/frames")
        status = (await observer.cmd("status"))["data"]
        self.assertEqual(status["x"]["camera"]["captured"], 1)

    async def test_errors(self):
        await self.start_camera(timeout_s=0.5)
        r = await self.brain.cmd("camera.capture", {"view_ids": ["back"]})
        self.assertEqual(r["code"], "unsupported")
        r = await self.brain.cmd("camera.capture", {})
        self.assertEqual(r["code"], "bad_request")
        self.fake.inject("hang")
        self.addCleanup(self.fake.inject, "hang", False)
        other = await Client.open(self.raw["socket"])
        self.addCleanup(other.close)
        t0 = time.monotonic()
        first = asyncio.ensure_future(self.brain.cmd("camera.capture", {"view_ids": ["front"]}))
        await asyncio.sleep(0.1)
        self.assertEqual((await other.cmd("camera.capture", {"view_ids": ["front"]}))["code"], "busy")
        r = await first
        self.assertEqual(r["code"], "not_ready")
        self.assertLess(time.monotonic() - t0, 1.0, "信封层按时限回，不等卡住的后端")
        self.assertEqual((await other.cmd("camera.capture", {"view_ids": ["front"]}))["code"], "not_ready")
        # 取图卡着，运动照常：停止、状态不受影响
        receipt = (await other.cmd("stop", {"reason": "test"}))["data"]
        self.assertTrue(receipt["stopped"])

    async def test_without_a_camera(self):
        await self.start()
        self.assertEqual((await self.brain.cmd("camera.views"))["data"], {"views": []})
        r = await self.brain.cmd("camera.capture", {"view_ids": ["front"]})
        self.assertEqual(r["code"], "unsupported")
        self.assertIsNone((await self.brain.cmd("status"))["data"]["x"]["camera"])


class HangReleaseTest(unittest.TestCase):
    def test_close_releases_a_hung_fake(self):
        fake = FakeCamera()
        fake.inject("hang")
        done = threading.Event()
        threading.Thread(target=lambda: (fake.capture("front", 1), done.set()), daemon=True).start()
        fake.close()
        self.assertTrue(done.wait(2))


if __name__ == "__main__":
    unittest.main()
