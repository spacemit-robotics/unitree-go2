"""信封层：body/1 的服务端、测试口 bodytest/1、操作员入口（contracts/envelope、contracts/body、contracts/safety）。

每条指令一个任务，核心（body.py）的调用放进线程，不卡事件循环；每个连接自己的事件 seq；写不出去的积压超过上限
就断开那一条（E-5）。stop 不排在任何请求后面（S-4），按 S-3 的顺序做，各步有时限，超时记进 failures。
"""

from __future__ import annotations

import asyncio
import errno
import grp
import json
import logging
import os
import socket
import stat
import struct
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any, Callable

from .body import Body, Reply
from .camera.backend import CameraError
from .config import ARM_MAX_S

log = logging.getLogger(__name__)

MAX_LINE = 1 << 20
MAX_BACKLOG = 2 * MAX_LINE     # 对方没读走的超过这么多就断开；放得下一条最长的消息
TICK_S = 0.05
STEP_S = 0.3                   # 停止的取消动作、停每个运动来源各自的时限
SAFE_STOP_S = 1.0              # 本体安全停止（零速后站立）的时限
PLACE_TIMEOUT_S = 2.0          # 操作员标地名时等导航后端的线程多久
LOCATION_TIMEOUT_S = 0.5       # 大脑问"现在在哪"时等导航后端的线程多久（它一轮 0.05 s；大脑每轮规划前问一次，不能拖）
# 操作员的地名命令 → (导航后端的方法, 要不要地名)；后端没有这个方法回 unsupported（navigation/worker.py operate）
PLACE_COMMANDS = {
    "place.add": ("mark_place", True),
    "place.rm": ("forget_place", True),
    "place.list": ("list_places", False),
}


def encode(msg: dict[str, Any]) -> bytes:
    return json.dumps(msg, ensure_ascii=False, separators=(",", ":")).encode() + b"\n"


def run_daemon(fn: Callable[[], Any]) -> asyncio.Future:
    """在守护线程里跑阻塞调用：卡住的（假存储、不回的 go2）不拖住退出。"""
    loop = asyncio.get_running_loop()
    fut = loop.create_future()

    def done(value: Any, error: BaseException | None) -> None:
        if not fut.done():
            fut.set_exception(error) if error else fut.set_result(value)

    def work() -> None:
        try:
            value, error = fn(), None
        except BaseException as e:  # noqa: BLE001 — 交给等它的人
            value, error = None, e
        try:
            loop.call_soon_threadsafe(done, value, error)
        except RuntimeError:   # 事件循环已经关了（服务在退出）：没人等这个结果了，例如停止时不等的锁存落盘
            pass

    threading.Thread(target=work, daemon=True).start()
    return fut


def peer_uid(sock: Any) -> int | None:
    """Unix 套接字对端的用户 id；拿不到是 None。"""
    try:
        if hasattr(socket, "SO_PEERCRED"):
            creds = sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("3i"))
            return struct.unpack("3i", creds)[1]
        # macOS（开发机）：LOCAL_PEERCRED 回 struct xucred {u_int version; uid_t uid; ...}
        creds = sock.getsockopt(0, getattr(socket, "LOCAL_PEERCRED", 1), struct.calcsize("IIh16I"))
        return struct.unpack_from("II", creds)[1]
    except OSError:
        return None


class Peer:
    def __init__(self, writer: asyncio.StreamWriter) -> None:
        self.writer = writer
        self.seq = 0
        self.closed = False

    def send(self, msg: dict[str, Any]) -> None:
        if self.closed:
            return
        self.writer.write(encode(msg))
        backlog = self.writer.transport.get_write_buffer_size()
        if backlog > MAX_BACKLOG:
            log.warning("对方有 %d 字节没读走，超过上限，断开", backlog)
            self.close()

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            self.writer.transport.abort()

    def hello(self, data: dict[str, Any]) -> None:
        self.send({"v": 1, "type": "hello", "seq": self.seq, "stamp_ns": time.monotonic_ns(),
                   "clock_domain": "monotonic", "data": data})

    def event(self, name: str, data: dict[str, Any]) -> None:
        self.seq += 1
        self.send({"v": 1, "type": "event", "name": name, "seq": self.seq, "stamp_ns": time.monotonic_ns(),
                   "clock_domain": "monotonic", "data": data})

    def reply(self, cid: Any, ok: bool = True, code: str = "ok", message: str = "",
              data: dict[str, Any] | None = None) -> None:
        self.send({"v": 1, "type": "reply", "id": cid, "ok": ok, "code": code, "message": message, "data": data or {}})


class Server:
    def __init__(self, body: Body, config, *, test_socket: str = "", test_port: Any = None) -> None:
        self.body, self.config = body, config
        self.test_socket, self.test_port = test_socket, test_port
        self.peers: set[Peer] = set()
        self.hung: set[str] = set()          # 测试口 source.hang：这些运动来源的停止接口不返回
        self._stopping = 0
        self._stop_workers: set[asyncio.Future] = set()
        self.pool = ThreadPoolExecutor(max_workers=8, thread_name_prefix="body")
        self.loop: asyncio.AbstractEventLoop | None = None
        self.servers: list[asyncio.AbstractServer] = []
        self.tasks: set[asyncio.Task[Any]] = set()
        self._ticking = threading.Event()
        self._tick_thread: threading.Thread | None = None
        body.emit, body.request_stop = self.emit, self.request_stop

    # ---- 起停 ----

    async def start(self) -> None:
        self.loop = asyncio.get_running_loop()
        try:
            self.servers.append(await self._listen(self.config.socket, self._serve_body, self.config.socket_group))
            self.servers.append(await self._listen(self.config.operator_socket, self._serve_operator))
            if self.test_port is not None:
                self.servers.append(await self._listen(self.test_socket, self._serve_test))
            for listener in self.servers:
                await listener.start_serving()
        except BaseException:
            await self.close()
            raise
        self._ticking.set()
        self._tick_thread = threading.Thread(target=self._tick, name="body-tick", daemon=True)
        self._tick_thread.start()
        log.info("body/1 在 %s；操作员入口 %s%s", self.config.socket, self.config.operator_socket,
                 f"；测试口 {self.test_socket}" if self.test_port is not None else "")

    async def _listen(self, path: str, handler: Callable, group: str | None = None) -> asyncio.AbstractServer:
        # asyncio 按路径监听会先 unlink 同名套接字。显式 bind，防止夺走另一个进程的入口。
        target = Path(path)
        target.parent.mkdir(mode=0o750, parents=True, exist_ok=True)
        if os.path.lexists(path):
            info = target.lstat()
            if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.geteuid():
                raise FileExistsError(f"拒绝覆盖已有文件：{path}")
            with socket.socket(socket.AF_UNIX) as probe:
                probe.setblocking(False)
                if probe.connect_ex(path) != errno.ECONNREFUSED:
                    raise FileExistsError(f"套接字已在使用：{path}")
            target.unlink()  # 本用户异常退出后留下的死套接字
        listener = socket.socket(socket.AF_UNIX)
        try:
            listener.bind(path)
            if group:
                os.chown(path, -1, grp.getgrnam(group).gr_gid)
            os.chmod(path, 0o660 if group else 0o600)
            return await asyncio.start_unix_server(handler, sock=listener, limit=MAX_LINE + 1, start_serving=False)
        except BaseException:
            listener.close()
            raise

    async def stop_ticking(self, timeout: float = 1.0) -> None:
        """节拍停下（退出时）：之后不再轮询动作、不再转发速度。"""
        self._ticking.clear()
        if self._tick_thread is not None:
            await asyncio.get_running_loop().run_in_executor(None, self._tick_thread.join, timeout)

    async def close(self) -> None:
        self._ticking.clear()
        for s in self.servers:
            s.close()
        for p in list(self.peers):
            p.close()
        self.pool.shutdown(wait=False, cancel_futures=True)

    def _tick(self) -> None:
        while self._ticking.is_set():
            try:
                self.body.tick()
            except Exception:  # 节拍不能停：runner 出错记日志，动作会因超时结束
                log.exception("节拍出错")
            time.sleep(TICK_S)

    def spawn(self, coro) -> None:
        task = asyncio.ensure_future(coro)
        self.tasks.add(task)
        task.add_done_callback(self.tasks.discard)

    # ---- 核心回调（任何线程）----

    def emit(self, name: str, data: dict[str, Any]) -> None:
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._broadcast, name, data)

    def _broadcast(self, name: str, data: dict[str, Any]) -> None:
        for p in list(self.peers):
            p.event(name, data)

    def request_stop(self, reason: str, code: str) -> None:
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self.spawn, self.stop(reason, code))

    # ---- 停止（S-3、S-10）----

    async def stop(self, reason: str, code: str = "stop") -> dict[str, Any]:
        self._stopping += 1
        try:
            return await self._stop(reason, code)
        finally:
            self._stopping -= 1

    def _worker(self, fn: Callable) -> asyncio.Future:
        # 超时只放弃等待。旧线程真正退出前，不能让操作员解锁、接受下一批动作。
        def finished(future: asyncio.Future) -> None:
            self._stop_workers.discard(future)
            if not future.cancelled() and (error := future.exception()) is not None:
                log.error("停止工作线程失败：%s", error)

        worker = run_daemon(fn)
        self._stop_workers.add(worker)
        worker.add_done_callback(finished)
        return worker

    async def _stop(self, reason: str, code: str) -> dict[str, Any]:
        body, failures = self.body, []
        # 立即生效的几步：不拿动作路径的锁（S-4）
        body.latch.trip(reason)
        body.new_epoch(stop_code=code)
        body.holder = None
        body.gate.close("stop_latched")
        persist = self._worker(body.latch.persist)
        zero = self._worker(lambda: body.output.zero("stop_latched"))
        body.changed(force=True)
        # 取消动作、停运动来源、本体安全停止：各有时限，失败、超时都接着做后面的
        await self._step(failures, "取消动作", asyncio.shield(self._worker(lambda: body.abort_all(code))), STEP_S)
        for name in body.sources():
            await self._step(failures, f"停运动来源 {name}", self._stop_source(name, zero), STEP_S)
        problem = await self._step(failures, "本体安全停止", asyncio.shield(self._worker(body.safe_stop)), SAFE_STOP_S)
        if problem:
            failures.append(f"本体安全停止：{problem}")
        moving = body.moving_sources()
        if moving:
            failures.append(f"核实：{'、'.join(moving)} 还在动")
        await asyncio.wait([persist], timeout=0.05)
        persisted = persist.done() and not persist.cancelled() and persist.exception() is None
        log.warning("停止（%s）：%s", reason, "；".join(failures) or "各步都成功")
        return {"latched": True, "persisted": persisted, "stopped": not failures, "epoch": body.epoch,
                "failures": failures}

    async def _step(self, failures: list[str], what: str, aw, limit: float) -> Any:
        try:
            return await asyncio.wait_for(aw, limit)
        except asyncio.TimeoutError:
            failures.append(f"{what}：{limit} s 内没返回")
        except Exception as e:
            failures.append(f"{what}：{e}")
        return None

    async def _stop_source(self, name: str, zero: asyncio.Future) -> None:
        if name in self.hung:
            await asyncio.Event().wait()     # 测试口：这个来源的停止接口不返回
        if name == "velocity":
            await asyncio.shield(zero)
        elif name == "follow":
            while self.body.output.follow_pending():
                await asyncio.sleep(0.02)
        elif name == "navigation":
            # 清导航后端的目标：取消动作那一步清过一次，这里不管有没有动作再清一次（残留的目标，S-2），
            # 等后端确认清了、不在动。只读快照，不调后端：后端卡住由这一步的时限兜底
            token = self.body.stop_navigation()
            while not self.body.navigation.confirmed(token):
                await asyncio.sleep(0.02)
        # skill：我们发起的技能已在取消动作那一步结束，回站立由本体安全停止做

    # ---- body/1 ----

    async def _serve_body(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        peer = Peer(writer)
        peer.hello({"protocol": 1, "contract": "body/1", "state": self.body.state(),
                    "capabilities": self.body.capabilities()})
        self.peers.add(peer)
        try:
            await self._read(reader, peer, self._body_command)
        finally:
            self.peers.discard(peer)
            peer.close()
            self.body.disconnected(peer)     # 只拿租约的锁，不会卡住

    async def _read(self, reader: asyncio.StreamReader, peer: Peer, handle: Callable) -> None:
        while not peer.closed:
            try:
                line = await reader.readline()
            except ValueError:   # 超过 MAX_LINE
                log.warning("一行超过 %d 字节，断开", MAX_LINE)
                peer.close()
                return
            except (ConnectionError, OSError):
                return
            if not line:
                return
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            if not isinstance(msg, dict) or msg.get("type") != "cmd":
                continue
            self.spawn(self._command(peer, msg, handle))

    async def _command(self, peer: Peer, msg: dict[str, Any], handle: Callable) -> None:
        name, cid, args = msg.get("name"), msg.get("id"), msg.get("args", {})
        try:
            if not isinstance(name, str) or not isinstance(args, dict):
                raise Reply("bad_request", "name 要是字符串，args 要是对象")
            data = await handle(peer, name, args)
            peer.reply(cid, data=data)
        except Reply as r:
            peer.reply(cid, False, r.code, r.message, r.data)
        except Exception as e:
            log.exception("处理 %s 出错", name)
            peer.reply(cid, False, "internal", str(e))

    async def _body_command(self, peer: Peer, name: str, args: dict[str, Any]) -> dict[str, Any]:
        body = self.body
        if name == "stop":
            return await self.stop(str(args.get("reason") or "stop"))
        calls: dict[str, Callable[[], dict[str, Any]]] = {
            "status": body.state,
            "lease.acquire": lambda: body.acquire(peer),
            "lease.renew": lambda: body.renew(peer, args.get("epoch")),
            "lease.release": lambda: body.release(peer, args.get("epoch")),
            "action.submit": lambda: body.submit(peer, args),
            "action.cancel": lambda: body.cancel(peer, args.get("action_key")),
            "action.get": lambda: body.get(args.get("action_key")),
            "actions.list": lambda: {"actions": body.list()},
        }
        if name in ("camera.views", "camera.capture"):
            return await self._camera(name, args)
        if name == "location.get":
            return await self._location()
        call = calls.get(name)
        if call is None:
            raise Reply("unsupported", f"不认识的指令 {name}")
        return await self.loop.run_in_executor(self.pool, call)

    async def _location(self) -> dict[str, Any]:
        """位置（contracts/body「位置」）：任何连接都能调，不要租约，不动。投递给导航后端的线程（和别的调用一样一个
        接一个），在事件循环里等它这一轮做完；不进 body 的线程池、不拿 body 的锁。后端卡住就回 not_ready。"""
        worker = self.body.navigation
        if worker is None:
            raise Reply("unsupported", "这台没开导航（navigation.backend = none）")
        token = worker.locate()
        deadline = time.monotonic() + LOCATION_TIMEOUT_S
        while (answer := worker.answer(token)) is None:
            if time.monotonic() > deadline:
                raise Reply("not_ready", f"导航后端 {LOCATION_TIMEOUT_S:g} s 没回（卡住了？）")
            await asyncio.sleep(0.01)
        return answer[1]

    async def _camera(self, name: str, args: dict[str, Any]) -> dict[str, Any]:
        """取图（contracts/body「取图」）：任何连接都能调，不要租约。不进 body 的线程池、不拿 body 的锁：
        begin() 只拿相机自己的小锁就返回，取图在相机的线程里（camera/worker.py），总时限在这里掐。"""
        camera = self.body.camera
        if name == "camera.views":
            return {"views": [] if camera is None else camera.views()}
        if camera is None:
            raise Reply("unsupported", "这台没接相机（camera.backend = none）")
        try:
            future = camera.begin(args.get("view_ids"))
        except CameraError as e:
            raise Reply(e.code, e.message) from None
        try:
            return await asyncio.wait_for(asyncio.wrap_future(future), camera.timeout_s)
        except asyncio.TimeoutError:
            raise Reply("not_ready", f"取图超时（{camera.timeout_s:g} s）") from None
        except CameraError as e:
            raise Reply(e.code, e.message) from None

    # ---- 测试口 bodytest/1 ----

    async def _serve_test(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        peer = Peer(writer)
        try:
            peer.hello({"protocol": 1, "contract": "bodytest/1", "supports": list(self.test_port.supports)})
            await self._read(reader, peer, self._test_command)
        finally:
            peer.close()

    async def _test_command(self, peer: Peer, name: str, args: dict[str, Any]) -> dict[str, Any]:
        if name == "sources.list":
            return {"sources": self.body.sources()}
        if name == "source.hang":
            source = args.get("source")
            if source not in self.body.sources():
                raise Reply("bad_request", f"没有运动来源 {source}")
            (self.hung.add if args.get("hang") else self.hung.discard)(source)
            return {}
        if name not in self.test_port.supports:
            raise Reply("unsupported", f"不认识的指令 {name}")
        return await self.loop.run_in_executor(self.pool, self.test_port.handle, name, args)

    # ---- 操作员入口（S-6）----

    async def _serve_operator(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        """一行 JSON 一问一答：{"cmd": "unlock"} / {"cmd": "status"} / {"cmd": "arm", "seconds": …} / {"cmd":
        "disarm"} /
        {"cmd": "place.add", "name": …}（place.rm、place.list 同理）。只认 operator_uids 里的用户（默认只有 root）。"""
        uid = peer_uid(writer.get_extra_info("socket"))
        try:
            line = await reader.readline()
            if uid is None or uid not in self.config.operator_uids:
                answer = {"ok": False, "message": f"用户 {uid} 不能操作（只认 {list(self.config.operator_uids)}）"}
            else:
                try:
                    msg = json.loads(line)
                    cmd = msg.get("cmd")
                except (ValueError, AttributeError):
                    msg, cmd = {}, None
                answer = await self.loop.run_in_executor(self.pool, self._operator, cmd, msg)
            writer.write(encode(answer))
            await writer.drain()
        except (ConnectionError, OSError, ValueError):
            pass
        finally:
            writer.close()

    def _operator(self, cmd: Any, msg: dict[str, Any] | None = None) -> dict[str, Any]:
        body = self.body
        if cmd == "status":
            return {"ok": True, "state": body.state()}
        if cmd in PLACE_COMMANDS:
            return self._place(cmd, (msg or {}).get("name"))
        if cmd == "arm":
            return self._arm((msg or {}).get("seconds"))
        if cmd == "disarm":
            was = body.disarm()
            body.changed(force=True)
            return {"ok": True, "message": "已撤防" if was else "本来就没布防"}
        if cmd != "unlock":
            return {"ok": False,
                    "message": f"不认识 {cmd!r}（unlock / status / arm / disarm / {' / '.join(PLACE_COMMANDS)}）"}
        revision = body.latch.revision
        if self._stopping or self._stop_workers:
            return {"ok": False, "message": "停止尚未完成，不能解锁"}
        if not body.latch.latched:
            return {"ok": True, "message": "没锁存"}
        problem = body.unlock_check()
        if problem:
            return {"ok": False, "message": problem}
        try:
            body.latch.clear(revision)       # 先落盘、再生效
        except OSError as e:
            return {"ok": False, "message": f"落盘失败，没解锁：{e}"}
        log.warning("操作员解锁")
        body.changed(force=True)
        return {"ok": True, "message": "已解锁"}

    def _arm(self, seconds: Any) -> dict[str, Any]:
        """布防：high 的能力（直立、倒立、空翻）在这段时间里可用，大脑做之前还要语音确认。到点自己撤。"""
        body = self.body
        if seconds is None:
            seconds = self.config.arm_default_s
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not 10 <= seconds <= ARM_MAX_S:
            return {"ok": False, "message": f"布防多久要在 10～{ARM_MAX_S:g} 秒之间"}
        titles = body._high_titles()
        if not titles:
            return {"ok": False, "message": "这个 runtime 没有要布防的动作"}
        if body.latch.latched:
            return {"ok": False, "message": "停止锁存着，先 unlock 再布防"}
        body.arm(float(seconds))
        off = [f"{body.runners[c].describe()['title']}（{why}）" for c, why in self.config.skills_off.items()
               if body.runners[c].describe()["risk_class"] == "high"]
        return {
            "ok": True,
            "armed_s": seconds,
            "message": f"已布防 {seconds / 60:.0f} 分钟：{'、'.join(titles)}。做之前狗会先问、要答是；"
            "周围清场，遥控在手。"
            + (f" 其中这只狗关掉的：{'；'.join(off)}。" if off else ""),
        }

    def _place(self, cmd: str, name: Any) -> dict[str, Any]:
        """地名表（pct 后端）：经导航后端的线程做，和别的调用一样一个接一个；在操作员线程里等结果。"""
        worker = self.body.navigation
        if worker is None:
            return {"ok": False, "message": "没开导航（navigation.backend = none）"}
        method, args = PLACE_COMMANDS[cmd]
        if args and (not isinstance(name, str) or not name.strip()):
            return {"ok": False, "message": "要写地名"}
        token = worker.operate(method, *((name.strip(),) if args else ()))
        deadline = time.monotonic() + PLACE_TIMEOUT_S
        while (answer := worker.answer(token)) is None:
            if time.monotonic() > deadline:
                return {"ok": False, "message": f"导航后端 {PLACE_TIMEOUT_S:g} s 没回（卡住了？）"}
            time.sleep(0.02)
        ok, value = answer
        if not ok:
            return {"ok": False, "message": value[1] or value[0], "code": value[0]}
        if cmd == "place.add":
            self.body.changed(force=True)    # 地名表变了：下一拍按描述符推 capabilities.changed
            was = value.get("replaced")
            message = (
                f"标好了「{value['name']}」：map ({value['x']:.2f}, {value['y']:.2f})，朝向 {value['yaw_deg']:.0f}°，"
                f"2 s 内抖动 {value['spread_m'] * 100:.0f} cm"
                + (f"（原来在 ({was['x']:.2f}, {was['y']:.2f})）" if was else "")
            )
            return {"ok": True, "message": message, "place": value}
        if cmd == "place.rm":
            self.body.changed(force=True)
            return {"ok": True, "message": f"删了「{value['name']}」"}
        return {"ok": True, "state": value}
