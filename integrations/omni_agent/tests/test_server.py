"""信封层对着测试模式（假 go2）跑：停止回执、操作员入口只认配置的用户、未知指令。完整的契约用例见
test_conformance.py。"""

import asyncio
import grp
import json
import os
import socket
import stat
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from go2_runtime.app import build, build_camera
from go2_runtime.body import Body
from go2_runtime.config import parse
from go2_runtime.safety.latch import UNLATCHED, Latch, write_state
from go2_runtime.server import Server


class Client:
    def __init__(self, reader, writer):
        self.reader, self.writer, self.n, self.events = reader, writer, 0, []

    @classmethod
    async def open(cls, path):
        c = cls(*await asyncio.open_unix_connection(path, limit=1 << 21))
        c.hello = json.loads(await c.reader.readline())
        return c

    async def cmd(self, name, args=None):
        self.n += 1
        cid = f"t-{self.n}"
        self.writer.write(
            json.dumps({"v": 1, "type": "cmd", "id": cid, "name": name, "args": args or {}}).encode() + b"\n"
        )
        while True:
            msg = json.loads(await asyncio.wait_for(self.reader.readline(), 5))
            if msg["type"] == "reply" and msg["id"] == cid:
                return msg
            self.events.append(msg)

    async def wait_event(self, pred, timeout=10):
        deadline = time.monotonic() + timeout
        while True:
            for e in self.events:
                if pred(e):
                    return e
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            try:
                self.events.append(json.loads(await asyncio.wait_for(self.reader.readline(), left)))
            except asyncio.TimeoutError:
                return None

    def close(self):
        self.writer.close()


async def operator(path, cmd, **fields):
    reader, writer = await asyncio.open_unix_connection(path)
    writer.write(json.dumps({"cmd": cmd, **fields}).encode() + b"\n")
    answer = json.loads(await reader.readline())
    writer.close()
    return answer


class ServerCase(unittest.IsolatedAsyncioTestCase):
    """测试模式起一个 runtime（假 go2 + 测试口），大脑连上；用例自己调 start()。"""

    async def asyncSetUp(self):
        directory = tempfile.TemporaryDirectory(dir="/tmp")   # Unix 套接字路径不能太长
        self.addCleanup(directory.cleanup)
        tmp = directory.name
        self.dir = Path(tmp)
        self.raw = {"socket": f"{tmp}/body.sock", "operator_socket": f"{tmp}/op.sock", "state_dir": f"{tmp}/state",
                    "operator_uids": [os.getuid()]}
        write_state(Path(tmp) / "state" / "latch.json", dict(UNLATCHED))

    async def start(self, **overrides):
        config = parse({**self.raw, **overrides})
        link, telemetry, navigator, test_port, closers = build(config, test_mode=True)
        camera, camera_closers = build_camera(config, test_mode=True)
        closers = camera_closers + closers
        self.body = Body(config, link, telemetry, navigator=navigator, camera=camera)
        self.server = Server(self.body, config, test_socket=f"{self.dir}/test.sock", test_port=test_port(self.body))
        deadline = time.monotonic() + 5
        while not (self.body.ownership.owned and self.body.state()["motion_ready"]) and time.monotonic() < deadline:
            self.body.tick()
            await asyncio.sleep(0.05)
        await self.server.start()
        self.addAsyncCleanup(self.server.close)
        for close in closers:
            self.addCleanup(close)
        if self.body.navigation is not None:
            self.addCleanup(self.body.navigation.close)
        self.brain = await Client.open(config.socket)
        self.addCleanup(self.brain.close)

    def tick_before_abort(self):
        """固定竞态顺序：stop 已换掉 epoch，节拍先于取消线程拿到动作锁。"""
        abort = self.body.abort_all

        def tick_then_abort(code):
            self.body.tick()
            abort(code)

        self.enterContext(patch.object(self.body, "abort_all", tick_then_abort))


class ServerTest(ServerCase):
    async def test_ai_uses_flat_walk_in_test_mode(self):
        await self.start()
        status = self.body.link.status()
        self.assertEqual(status.mode, "walk")
        self.assertTrue(status.ai_agent_enabled)
        self.assertFalse(status.navigation_enabled)

    async def test_peer_eof_closes_both_body_and_test_connections(self):
        await self.start()
        for name in ("body", "test"):
            reader, writer = await asyncio.open_unix_connection(self.dir / f"{name}.sock")
            try:
                self.assertTrue(await asyncio.wait_for(reader.readline(), 2))
                writer.write_eof()
                self.assertEqual(await asyncio.wait_for(reader.read(), 2), b"")
            finally:
                writer.close()
                await writer.wait_closed()

    async def test_shared_body_keeps_operator_and_test_sockets_private(self):
        await self.start(socket_group=grp.getgrgid(os.getegid()).gr_name)
        for name, mode in (("body", 0o660), ("op", 0o600), ("test", 0o600)):
            info = (self.dir / f"{name}.sock").stat()
            self.assertEqual(stat.S_IMODE(info.st_mode), mode)
            if name == 'body':
                self.assertEqual(info.st_gid, os.getegid())

    async def test_never_unlink_live_listener_file_or_symlink(self):
        await self.start()
        target = self.dir / "data"
        target.write_text("preserve")
        (self.dir / "alias").symlink_to(target)
        for name in ("body.sock", "data", "alias"):
            path = self.dir / name
            before = path.lstat().st_ino
            with self.assertRaises(FileExistsError):
                await self.server._listen(str(path), self.server._serve_body)
            self.assertEqual(path.lstat().st_ino, before)
        self.assertEqual(target.read_text(), "preserve")

    async def test_restart_recovers_stale_socket(self):
        with socket.socket(socket.AF_UNIX) as old:
            old.bind(self.raw["socket"])
        await self.start()

    async def test_stop_revokes_before_waiting_for_a_stuck_velocity_write(self):
        await self.start()
        epoch = await self.walk()
        entered, release = threading.Event(), threading.Event()
        observer = await Client.open(self.raw["socket"])
        self.addCleanup(observer.close)
        send = self.body.link.send_velocity

        def blocked(source, vx, vy, yaw):
            if any((vx, vy, yaw)) and not entered.is_set():
                entered.set()
                release.wait(5)
            return send(source, vx, vy, yaw)

        self.body.link.send_velocity = blocked
        try:
            self.assertTrue(await asyncio.to_thread(entered.wait, 1))
            stop = asyncio.create_task(self.brain.cmd("stop", {"reason": "blocked_driver"}))
            async with asyncio.timeout(0.5):
                while not self.body.latch.latched:
                    await asyncio.sleep(0.005)
            self.assertNotEqual(self.body.epoch, epoch)
            self.assertIsNone(self.body.holder)
            self.assertFalse(self.body.gate.open)
            self.assertFalse(release.is_set())
            self.assertTrue((await asyncio.wait_for(observer.cmd("status"), 0.4))["ok"])
            receipt = (await asyncio.wait_for(stop, 3))["data"]
            self.assertFalse(receipt["stopped"])
            self.assertTrue(any("velocity" in failure for failure in receipt["failures"]))
            self.assertFalse((await operator(self.raw["operator_socket"], "unlock"))["ok"])
        finally:
            release.set()

    async def test_write_failure_does_not_restore_an_old_unlock(self):
        await self.start()

        def fail():
            raise OSError("injected storage failure")

        self.body.latch.persist = fail
        reply = await self.brain.cmd("stop", {"reason": "disk_error"})
        self.assertTrue(reply["ok"], reply)
        self.assertTrue(reply["data"]["latched"])
        self.assertFalse(reply["data"]["persisted"])
        self.assertTrue(Latch(self.body.latch.path).latched)

    async def walk(self):
        epoch = (await self.brain.cmd("lease.acquire"))["data"]["epoch"]
        r = await self.brain.cmd("action.submit", {"action_key": "w", "capability_id": "move_relative", "epoch": epoch,
                                                   "args": {"direction": "forward", "distance_m": 3.0}})
        self.assertTrue(r["ok"], r)
        await asyncio.sleep(0.5)
        return epoch

    async def test_stop_receipt_and_latch(self):
        await self.start()
        epoch = await self.walk()
        stopper = await Client.open(self.raw["socket"])
        self.addCleanup(stopper.close)
        t0 = time.monotonic()
        receipt = (await stopper.cmd("stop", {"reason": "test"}))["data"]
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertEqual({k: receipt[k] for k in ("latched", "persisted", "stopped", "failures")},
                         {"latched": True, "persisted": True, "stopped": True, "failures": []})
        self.assertNotEqual(receipt["epoch"], epoch)
        end = await self.brain.wait_event(lambda e: e.get("name") == "action.end")
        self.assertEqual((end["data"]["state"], end["data"]["code"], end["data"]["halted"]), ("canceled", "stop", True))
        self.assertTrue(json.loads((self.dir / "state" / "latch.json").read_text())["latched"])
        r = await self.brain.cmd("action.submit", {"action_key": "late", "capability_id": "sit", "epoch": epoch,
                                                   "args": {}})
        self.assertEqual(r["code"], "stop_latched")
        self.assertEqual(await operator(self.raw["operator_socket"], "unlock"), {"ok": True, "message": "已解锁"})
        self.assertFalse(json.loads((self.dir / "state" / "latch.json").read_text())["latched"])

    async def test_stop_during_motion_tick(self):
        await self.start()
        epoch = await self.walk()
        self.tick_before_abort()
        reply = await self.brain.cmd("stop", {"reason": "operator"})
        self.assertTrue(reply["data"]["stopped"])
        self.assertTrue(reply["data"]["latched"])
        self.assertFalse(self.body.gate.open)
        self.assertFalse(self.body.output.moving())
        end = (await self.brain.wait_event(lambda e: e.get("name") == "action.end"))["data"]
        self.assertEqual((end["state"], end["code"], end["halted"]), ("canceled", "stop", True))
        self.assertEqual(self.body.get("w")["code"], "stop")
        late = await self.brain.cmd("action.submit", {"action_key": "late", "capability_id": "sit", "epoch": epoch})
        self.assertEqual(late["code"], "stop_latched")

    async def test_stop_during_skill_tick(self):
        await self.start()
        epoch = (await self.brain.cmd("lease.acquire"))["data"]["epoch"]
        reply = await self.brain.cmd("action.submit", {"action_key": "s", "capability_id": "sit", "epoch": epoch})
        self.assertTrue(reply["ok"], reply)
        self.tick_before_abort()
        await self.brain.cmd("stop", {"reason": "operator"})
        end = (await self.brain.wait_event(lambda e: e.get("name") == "action.end"))["data"]
        self.assertEqual((end["state"], end["code"]), ("canceled", "stop"))

    async def test_stalled_storage_does_not_hold_up_the_stop(self):
        await self.start()
        await self.walk()
        self.body.latch.stall.set()
        self.addCleanup(self.body.latch.stall.clear)
        t0 = time.monotonic()
        receipt = (await self.brain.cmd("stop", {"reason": "test"}))["data"]
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertEqual((receipt["persisted"], receipt["stopped"]), (False, True))

    async def test_operator_entry_only_for_configured_users(self):
        await self.start(operator_uids=[0] if os.getuid() else [12345])
        answer = await operator(self.raw["operator_socket"], "unlock")
        self.assertFalse(answer["ok"])
        self.assertIn("不能操作", answer["message"])

    async def test_operator_arms_high_skills_for_a_while(self):
        """直立、倒立、空翻（high）只在操作员布防时可用（omni-agent ADR-0004 限权）；停止过后要重新布防。"""
        await self.start()
        sock = self.raw["operator_socket"]

        def high():
            return {
                c["capability_id"] for c in self.body.capabilities() if c["risk_class"] == "high" and c["available"]
            }

        self.assertEqual(high(), set())
        answer = await operator(sock, "arm")
        self.assertEqual((answer["ok"], answer["armed_s"]), (True, 600.0))
        self.assertIn("后空翻", answer["message"])
        self.assertEqual(high(), {"handstand", "leggedstand", "backflip", "forward_flip", "right_flip"})
        pushed = await self.brain.wait_event(lambda e: e.get("name") == "capabilities.changed")
        self.assertIn("backflip", {c["capability_id"] for c in pushed["data"]["capabilities"] if c["available"]})
        self.assertEqual(await operator(sock, "disarm"), {"ok": True, "message": "已撤防"})
        self.assertEqual(high(), set())
        self.assertEqual((await operator(sock, "disarm"))["message"], "本来就没布防")
        self.assertFalse((await operator(sock, "arm", seconds=5))["ok"])            # 太短
        self.assertFalse((await operator(sock, "arm", seconds=86400))["ok"])        # 太长
        self.assertTrue((await operator(sock, "arm", seconds=120))["ok"])
        await self.brain.cmd("stop", {"reason": "test"})
        self.assertEqual(high(), set())
        answer = await operator(sock, "arm")
        self.assertEqual((answer["ok"], "先 unlock" in answer["message"]), (False, True))
        await operator(sock, "unlock")
        self.assertEqual(high(), set())                                             # 解锁不把布防带回来

    async def test_unlock_is_refused_on_the_body_contract(self):
        await self.start()
        await self.brain.cmd("stop", {"reason": "test"})
        for name in ("unlock", "latch.clear", "x.go2.unlock"):
            self.assertEqual((await self.brain.cmd(name))["code"], "unsupported")
        self.assertTrue(self.body.latch.latched)


if __name__ == "__main__":
    unittest.main()
