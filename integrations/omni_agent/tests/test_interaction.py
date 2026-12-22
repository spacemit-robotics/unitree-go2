"""用真实 omni-agent run core + chat 验证适配器，所有套接字只在临时目录内。"""

import asyncio
import json
import os
import sys
from pathlib import Path

from test_server import ServerCase

HERE = Path(__file__).resolve().parents[1]


class TextInteractionTests(ServerCase):
    async def launch(self, *args, **kwargs):
        env = dict(os.environ, PYTHONUNBUFFERED="1", LLM_API_KEY="offline-test", NO_PROXY="*", no_proxy="*")
        env["PYTHONPATH"] = os.pathsep.join(
            str(Path(p).resolve()) for p in env.get("PYTHONPATH", "").split(os.pathsep) if p
        )
        cmd = [sys.executable, "-m", "omni_agent", "--root", str(self.dir), *args]
        proc = await asyncio.create_subprocess_exec(*cmd, cwd=self.dir, env=env, **kwargs)

        async def cleanup():
            if proc.returncode is None:
                proc.terminate()
                try:
                    await asyncio.wait_for(proc.wait(), 3)
                except asyncio.TimeoutError:
                    proc.kill()
                    await proc.wait()

        self.addAsyncCleanup(cleanup)
        return proc

    async def wait_for(self, proc, command, predicate):
        for _ in range(160):
            self.assertIsNone(proc.returncode, f"进程退出 {proc.returncode}")
            state = (await self.brain.cmd(command))["data"]
            if predicate(state):
                return state
            await asyncio.sleep(0.05)
        self.fail(f"等待 {command} 超时：{state}")

    async def test_chat_move_and_stop(self):
        await self.check_move_and_stop("往前走两米", "forward", 2.0)

    async def test_offline_follow_confirm_and_exit(self):
        from go2_runtime.actions.follow import FollowRunner
        from test_follow import FollowLink

        await self.start()
        link = FollowLink(self.body.link)
        self.body.runners["follow_person"] = FollowRunner(self.body.link)
        chat = await self.local_chat()

        async def say(text):
            chat.stdin.write((text + "\n").encode())
            await chat.stdin.drain()

        link.busy = True
        self.body.capabilities_changed()
        await asyncio.sleep(0.1)
        await say("跟着我")
        self.assertIn("退出导航", (await asyncio.wait_for(chat.stdout.readline(), 5)).decode())
        link.busy = False
        self.body.capabilities_changed()
        await asyncio.sleep(0.1)
        await say("跟着我")
        self.assertIn("要我开启跟随", (await asyncio.wait_for(chat.stdout.readline(), 5)).decode())
        self.assertFalse(link.enabled)
        await say("好的")
        await self.wait_for(chat, "actions.list", lambda s: link.enabled and s["actions"])
        self.assertIn("好的", (await asyncio.wait_for(chat.stdout.readline(), 5)).decode())
        await say("别跟了")
        ended = await self.wait_for(chat, "actions.list", lambda s: s["actions"][0]["finished_at"])
        action, = ended["actions"]
        self.assertEqual((action["capability_id"], action["state"], action["halted"]),
                         ("follow_person", "canceled", True))
        self.assertFalse(link.enabled)
        self.assertTrue(self.body.ownership.owned)
        self.assertIn("已取消", (await asyncio.wait_for(chat.stdout.readline(), 5)).decode())
        await say("/quit")
        self.assertEqual(await asyncio.wait_for(chat.wait(), 5), 0)

    async def test_sidestep_defaults_to_one_metre(self):
        await self.check_move_and_stop("往左挪一点", "left", 1.0)

    async def test_sidestep_respects_explicit_distance(self):
        await self.check_move_and_stop("向右平移半米", "right", 0.5)

    async def check_move_and_stop(self, text, direction, distance_m):
        await self.start()
        chat = await self.local_chat()
        await self.drive_and_stop(chat, text, direction, distance_m)

    async def local_chat(self):
        # 复用产品的快脑规则。只连接本次测试创建的假身体，不加载语音、判断服务和慢脑。
        site = self.dir / "robot.toml"
        rules = (HERE / "config/robot.toml").read_text().split("[core.fast]", 1)[1].split("[planner.model]", 1)[0]
        site.write_text(
            'interaction = "text"\nstop_sources = ["remote"]\n[robot]\nname = "模拟狗"\n'
            f'[runtime]\nsocket = "{self.raw["socket"]}"\n[core.fast]{rules}'
        )
        core = await self.launch("run", "core", "--config", str(site))
        await self.wait_for(core, "status", lambda s: s["lease"]["held"] and s["motion_ready"]
                            and (self.dir / "run/omni-agent/text.sock").exists())
        chat = await self.launch("chat", stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE)
        self.assertTrue(await asyncio.wait_for(chat.stdout.readline(), 5))
        return chat

    async def drive_and_stop(self, chat, text, direction, distance_m):
        chat.stdin.write((text + "\n").encode())
        await chat.stdin.drain()
        active = await self.wait_for(
            chat, "actions.list", lambda s: s["actions"] and s["actions"][0]["state"] == "running"
        )
        action = active["actions"][0]
        self.assertEqual(action["capability_id"], "move_relative")
        self.assertEqual(action["args"]["direction"], direction)
        self.assertEqual(action["args"]["distance_m"], distance_m)
        chat.stdin.write(b"/stop\n")
        await chat.stdin.drain()
        ended = await self.wait_for(chat, "actions.list", lambda s: s["actions"][0]["finished_at"])
        self.assertEqual(len(ended["actions"]), 1)
        self.assertEqual(ended["actions"][0]["state"], "canceled")
        self.assertTrue(ended["actions"][0]["halted"])
        chat.stdin.write(b"/quit\n")
        await chat.stdin.drain()
        self.assertEqual(await asyncio.wait_for(chat.wait(), 5), 0)

    async def test_meeting_tour_delivers_all_four_photos_to_planner(self):
        # 使用真实 planner。只替换模型 HTTP 响应，按技能顺序发送工具调用，不测试图像识别。
        cfg = (HERE / "config/robot.toml").read_text()
        body = json.loads((HERE / "config/body.json").read_text())
        names = body["navigation"]["face_on_arrival"]
        self.assertEqual(names, ["会议室A", "会议室B", "会议室C", "会议室D"])
        places = [dict(name=name, x=(i + 1) * 0.28, y=0.0) for i, name in enumerate(names)]
        await self.start(navigation=dict(backend="fake", places=places, face_on_arrival=names),
                         camera=dict(backend="fake", frames_dir=str(self.dir / "frames")))
        photos = []
        prompts = []

        async def model(reader, writer):
            try:
                headers = await reader.readuntil(b"\r\n\r\n")
                size = int(headers.lower().split(b"content-length: ", 1)[1].split(b"\r\n", 1)[0])
                payload = json.loads(await reader.readexactly(size))
                prompt = json.dumps(payload["messages"], ensure_ascii=False)
                prompts.append(prompt)
                photos.append(prompt.count("data:image/jpeg;base64,"))
                actions = (await self.brain.cmd("actions.list"))["data"]["actions"]
                if len(actions) < len(names):
                    place = names[len(actions)]
                    step = dict(capability_id="body:navigate_place", args=dict(place=place), look=True,
                                announce="去" + place)
                    name, args = "propose", {"steps": [step]}
                else:
                    name = "done"
                    args = dict(outcome="succeeded", steps=[a["action_key"] for a in actions], reply="模拟巡视完成。")
                tool = dict(index=0, id=f"call{len(photos)}", type="function",
                            function=dict(name=name, arguments=json.dumps(args)))
                writer.write(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nConnection: close\r\n\r\n")
                for chunk in (dict(delta=dict(tool_calls=[tool])), dict(delta={}, finish_reason="tool_calls")):
                    writer.write(("data: " + json.dumps({"choices": [chunk]}) + "\n\n").encode())
                writer.write(b"data: [DONE]\n\n")
                await writer.drain()
            finally:
                writer.close()

        listener = await asyncio.start_server(model, "127.0.0.1", 0)
        self.addCleanup(listener.close)
        port = listener.sockets[0].getsockname()[1]
        url = f"http://127.0.0.1:{port}/v1"
        robot = cfg.split("[runtime]", 1)[0]
        robot = "\n".join(line for line in robot.splitlines() if not line.startswith("wake_word"))
        controls, planner = cfg.split("[core.limits]", 1)[1].split("[planner.model]", 1)
        site = self.dir / "tour.toml"
        site.write_text(
            'interaction = "text"\n' + robot + f'\n[runtime]\nsocket = "{self.raw["socket"]}"\n'
            f'[core.limits]{controls}[planner.model]\nbase_url = "{url}"\nmodel = "offline"\n'
            'vision = true\ncontext_window = 32768\nkeep_warm_s = 0\n[planner.context]'
            + planner.split("[planner.context]", 1)[1]
        )
        # 按整机的顺序先起核心，覆盖慢脑稍后上线、核心需要重连的情况。
        core_log = self.dir / "core.log"
        with core_log.open("wb") as log:
            core = await self.launch("run", "core", "--config", str(site), stderr=log)
        await self.wait_for(core, "status", lambda s: s["lease"]["held"] and s["motion_ready"]
                            and (self.dir / "run/omni-agent/text.sock").is_socket())
        planner_proc = await self.launch("run", "planner", "--config", str(site))
        # planner.sock 只表示服务在监听。等核心记录 hello，不能另连探测，后者会挤掉核心。
        async with asyncio.timeout(8):
            while not any(b"robot_brain.planner.link" in line and b"planner/1" in line
                          for line in core_log.read_bytes().splitlines()):
                self.assertIsNone(core.returncode, core_log.read_text(errors="replace"))
                self.assertIsNone(planner_proc.returncode, "慢脑在握手前退出")
                await asyncio.sleep(0.05)
        chat = await self.launch("chat", stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE)
        self.assertTrue(await asyncio.wait_for(chat.stdout.readline(), 5))
        chat.stdin.write("帮我找一间空会议室\n".encode())
        await chat.stdin.drain()
        for _ in range(12):
            line = await asyncio.wait_for(chat.stdout.readline(), 12)
            self.assertTrue(line)
            if "模拟巡视完成" in line.decode():
                break
        else:
            self.fail("没有收到收尾回复")
        self.assertIn("找会议室", prompts[0])
        self.assertIn("远程通知", prompts[0])
        self.assertEqual(photos, [0, 1, 2, 3, 4])
        actions = (await self.brain.cmd("actions.list"))["data"]["actions"]
        self.assertEqual([a["args"]["place"] for a in actions], names)
        self.assertEqual([a["state"] for a in actions], ["succeeded"] * 4)
        self.assertEqual(len(list((self.dir / "frames").glob("*.jpg"))), 4)
        chat.stdin.write(b"/quit\n")
        await chat.stdin.drain()
        self.assertEqual(await asyncio.wait_for(chat.wait(), 5), 0)
