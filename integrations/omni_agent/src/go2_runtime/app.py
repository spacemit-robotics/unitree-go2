"""进程入口：python -m go2_runtime --config <JSON> [--check] [--test-mode --test-socket <路径>]。"""

from __future__ import annotations

import argparse
import asyncio
import fcntl
import grp
import importlib
import os
import logging
import shutil
import signal
import sys
import time
from contextlib import contextmanager
from pathlib import Path

from . import config as configuration
from .body import Body
from .camera.frames import FrameStore
from .camera.worker import CameraWorker
from .server import Server, run_daemon

log = logging.getLogger("go2_runtime")
READY_TIMEOUT_S = 10.0
ROS_MODULES = (("rclpy", "ROS 2"), ("unitree_go2.srv", "unitree-go2 的消息"),
               ("unitree_go2.msg", "跟随控制消息"),
               ("std_msgs.msg", "ROS 2 的消息"),
               ("geometry_msgs.msg", "ROS 2 的消息"), ("sensor_msgs.msg", "ROS 2 的消息"))


def check(config: configuration.Config, test_mode: bool) -> list[str]:
    """启动前能查的都查：ROS 环境、目录。go2 节点在不在跑不查（装机时它可能还没起），起来后看状态里的 issues。"""
    problems = []
    if config.socket_group:
        try:
            gid = grp.getgrnam(config.socket_group).gr_gid
            if os.geteuid() != 0 and gid not in {os.getegid(), *os.getgroups()}:
                problems.append(f"当前用户不在 socket_group 指定的组 {config.socket_group} 中")
        except KeyError:
            problems.append(f"socket_group 指定的组不存在：{config.socket_group}")
    if not test_mode:
        if config.go2_robot in (None, "REPLACE_WITH_ROBOT") or config.ros_domain_id is None:
            problems.append("要按本机 /go2/status 填写 go2_robot 和 ros_domain_id")
        if config.navigation.backend == "pct" and config.navigation.map == "REPLACE_WITH_MAP":
            problems.append("navigation.map 要填写当前地图名")
        # 真的 import，不只找模块：消息的 C 扩展还要系统的 numpy，缺了只有 import 时才报
        for module, what in ROS_MODULES:
            try:
                importlib.import_module(module)
            except ImportError as e:
                problems.append(f"import {module}（{what}）不成：{e}。请先加载本机 ROS 2 和 unitree_go2 环境")
    state = Path(config.state_dir)
    if not state.is_dir() and not state.parent.is_dir():
        problems.append(f"state_dir 的上级目录 {state.parent} 不存在")
    if config.navigation.backend == "fake" and not test_mode:
        problems.append('navigation.backend = "fake" 只能和 --test-mode 一起用：假导航按假身体的位姿走，不能开到真狗上')
    if config.navigation.backend == "pct":
        if test_mode:
            problems.append("navigation.backend = \"pct\" 要真的 ROS 和导航栈，测试模式用 \"fake\"")
        else:
            try:
                importlib.import_module("nav_msgs.msg")
            except ImportError as e:
                problems.append(f"import nav_msgs.msg（导航栈的机身位姿）不成：{e}")
    if config.camera.backend == "fake" and not test_mode:
        problems.append("camera.backend = \"fake\" 只能和 --test-mode 一起用：假相机交的是一张灰图")
    if config.camera.backend == "snapshot":
        if test_mode:
            problems.append("camera.backend = \"snapshot\" 要真的 ROS 和快照节点，测试模式用 \"fake\"")
        else:
            try:
                importlib.import_module("std_srvs.srv")
            except ImportError as e:
                problems.append(f"import std_srvs.srv（快照节点的 Trigger）不成：{e}")
            if config.camera.direct is not None and shutil.which("ffmpeg") is None:
                problems.append("camera.direct 要 ffmpeg（开相机取一帧、裁、缩）：PATH 里没有")
    return problems


def build(config: configuration.Config, test_mode: bool):
    """(link, telemetry, navigator, test_port 工厂, closers)。navigator 是 None 时不提供 navigate_place。"""
    if test_mode:
        from .testport import TestPort, fake_body, fake_navigator
        link, telemetry, stop = fake_body(config)
        navigator = fake_navigator(config, telemetry) if config.navigation.backend == "fake" else None
        closers = [stop] + ([navigator.close] if navigator is not None else [])
        return link, telemetry, navigator, lambda body: TestPort(body, link, telemetry), closers
    if config.navigation.backend not in ("none", "pct"):   # check() 已经拦下；这里再挡一次，假导航绝不上真狗
        raise ValueError(f"navigation.backend = {config.navigation.backend!r} 不能用在生产模式")
    from .go2 import ros
    ros.init(config.ros_domain_id)
    link = ros.RosGo2(config.topics, set_mode_timeout_s=config.set_mode_timeout_s)
    telemetry = ros.RosTelemetry(config.topics)
    closers = [telemetry.close, link.close]
    navigator = None
    if config.navigation.backend == "pct":   # 导航栈和 go2 节点在同一个 domain
        from .navigation.pct import PlaceTable, RosPctLink
        nav = RosPctLink(config.navigation.topics, PlaceTable(config.places_file, config.navigation.map))
        navigator = nav.navigator
        closers.insert(0, nav.close)
    return link, telemetry, navigator, None, closers


def build_camera(config: configuration.Config, test_mode: bool):
    """(取图的 worker, closers)。backend 为 none 时 worker 是 None：camera.views 回空表，camera.capture 回 unsupported。
    snapshot 要在 build() 之后调（它用 build 起好的 rclpy）。"""
    cam = config.camera
    if cam.backend == "none":
        return None, []
    if cam.backend == "fake":
        if not test_mode:   # check() 已经拦下；这里再挡一次
            raise ValueError("camera.backend = \"fake\" 不能用在生产模式")
        from .camera.fake import FakeCamera
        backend = FakeCamera()
    else:
        from .camera.snapshot import SnapshotCamera
        backend = SnapshotCamera(cam.service, domain_id=cam.ros_domain_id)
        if cam.direct is not None:   # 相机的所有者没在跑时自己开相机取一张；在跑时照旧从它的帧里取
            from .camera.direct import DirectCamera, OwnerSwitchCamera, owner_problem
            unit = cam.owner_unit
            backend = OwnerSwitchCamera(backend, DirectCamera(cam.direct, unit), lambda: owner_problem(unit))
    worker = CameraWorker(backend, FrameStore(cam.frames_dir, cam.keep), cam.timeout_s)
    return worker, [worker.close, backend.close]


async def run(config: configuration.Config, test_mode: bool, test_socket: str) -> None:
    link, telemetry, navigator, test_port, closers = build(config, test_mode)
    camera, camera_closers = build_camera(config, test_mode)
    closers = camera_closers + closers   # 相机先关：snapshot 的 rclpy 上下文要在 go2 节点之前收
    body = Body(config, link, telemetry, navigator=navigator, camera=camera)
    server = Server(body, config, test_socket=test_socket, test_port=test_port(body) if test_port else None)
    if body.latch.latched:
        log.warning("停止锁存着（%s）：操作员检查后再用 ./run.sh ctl unlock",
                    body.latch.state["reason"])
    if test_mode:   # 等假狗站起来、交到大脑手里再开门，用例一上来就能动
        deadline = time.monotonic() + READY_TIMEOUT_S
        while time.monotonic() < deadline:
            body.tick()
            if body.ownership.owned and not [b for b in body.blockers(link.status(), body.clock())
                                             if b != "stop_latched"]:
                break
            await asyncio.sleep(0.05)
    await server.start()
    done = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, done.set)
    await done.wait()
    await shutdown(body, server)
    for close in closers:
        close()


async def shutdown(body: Body, server: Server, clear_s: float = 0.5) -> None:
    """退出：先关闸（节拍里的动作再发速度都出零），有动作在执行就锁存；节拍停下以后清导航的目标，最后再出一次零。
    只清理本进程已确认的目标。后端卡住不拖住退出（最多等 clear_s）。"""
    active = bool(body.active())
    log.info("退出：关闸、出零%s", "，有动作在执行，锁存" if active else "")
    body.gate.close("runtime_exit")
    if active:
        body.latch.trip("runtime_exit")
    zero = run_daemon(lambda: body.output.zero("runtime_exit"))
    await server.stop_ticking()
    if body.navigation is not None:
        token, deadline = body.stop_navigation(), time.monotonic() + clear_s
        while not body.navigation.confirmed(token) and time.monotonic() < deadline:
            await asyncio.sleep(0.02)
        if not body.navigation.confirmed(token):
            log.warning("退出时导航的目标 %.1f s 内没确认清掉", clear_s)
            body.latch.trip("navigation_not_cleared")
    try:
        await asyncio.wait_for(zero, 0.5)
        await asyncio.wait_for(run_daemon(lambda: body.output.zero("runtime_exit")), 0.5)
    except Exception:
        log.exception("退出时没能确认出零")
        body.latch.trip("zero_unconfirmed")
    await server.close()
    if body.navigation is not None:
        body.navigation.close()
    try:
        if body.latch.latched:
            await asyncio.wait_for(run_daemon(body.latch.persist), 0.5)
        elif not body.active() and not body.moving_sources():
            await asyncio.wait_for(run_daemon(body.latch.finish), 0.5)
    except (OSError, asyncio.TimeoutError):
        log.exception("退出时未确认锁存文件写入，下次启动需检查")


@contextmanager
def instance_lock(state_dir: str):
    # 在初始化 ROS、读取锁存之前排除同一台机器人上的重复启动。
    directory = Path(state_dir)
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (directory / "runtime.lock").open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError(f"{directory} 已有运行中的 Go2 适配器") from None
        yield


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m go2_runtime", description="Unitree Go2 的 body/1 runtime")
    ap.add_argument("--config", required=True, help="Go2 本体配置 body.json")
    ap.add_argument("--check", action="store_true", help="只校验，不启动")
    ap.add_argument("--test-mode", action="store_true", help="假 go2 + 测试口（一致性用例用，生产不开）")
    ap.add_argument("--test-socket", default="", help="测试口的套接字（--test-mode 时要写）")
    args = ap.parse_args(argv)
    try:
        config = configuration.load(args.config)
    except (OSError, ValueError) as e:
        print(f"go2 runtime 的配置不对：{e}", file=sys.stderr)
        return 1
    if args.test_mode and not args.test_socket:
        print("--test-mode 要写 --test-socket", file=sys.stderr)
        return 1
    problems = check(config, args.test_mode)
    if args.check or problems:
        for p in problems:
            print(f"go2 runtime：{p}", file=sys.stderr)
        return 1 if problems else 0
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    try:
        with instance_lock(config.state_dir):
            asyncio.run(run(config, args.test_mode, args.test_socket))
    except (OSError, RuntimeError) as exc:
        log.error("启动或运行失败：%s", exc)
        return 1
    return 0
