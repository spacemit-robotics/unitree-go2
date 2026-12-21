"""PCT 导航后端。

目标
- 地点用 map 坐标存储，机身相对运动用 odom 观测。定位数据不够新时，路线节点可能忽略
  map 目标。用路线状态的 request_id 确认接收，未确认时每隔 GOAL_ACK_S 重发，最多 GOAL_SENDS 次。
- 取消时以当前位置替换旧目标。确认收到原地目标前，旧路线仍可能有效。清目标和机身停稳分别核验。
- 不同版本的规划器可能在全局规划失败后转入局部规划，或直接报告失败。到点还要看水平距离和
  机身在 ARRIVE_STILL_S 内的移动量，避免依赖 completed 状态或受地面高度差影响。

速度与停止
- 后端默认订阅 /navigation/cmd_vel，AI 档由 runtime 通过输出闸门转发。位姿或速度过期时暂停转发。
  底盘导航档直接使用 /cmd_vel，不能与 Agent 的速度输入混用。

里程计重置与重新定位
- 位姿突跳先等 JUMP_RECOVER_S，短时跳回按毛刺处理。持续跳变后，即使旧状态仍为 LOCALIZED，
  也须等定位丢失后重新稳定，或位姿流中断后重启，才能恢复信任。
- 行进中短时丢失定位，等 RELOCALIZE_GRACE_S 让后端自行恢复。超时后交回导航动作处理，
  使原地搜索能在无进展超时前启动。

地名表（places.json，站点数据不进 git）由操作员标：遥控把狗带到地方、停稳，`sudo ./run.sh ctl place add <名字>`
（`mark_place()`：取最近 MARK_WINDOW_S 的位姿求平均）。表是在别的地图上标的，地名全部下线，要重标。

`PctNavigator` 不碰 ROS：消息由 `RosPctLink` 的回调喂进 `on_*()`，目标经构造时给的 `publish_goal` 发出去；单测直接喂。
后端工作线程串行处理目标，检查路线状态和发布目标时共用同一把锁。速度 sink 需要经过独立的输出闸门，在锁外调用。
"""

from __future__ import annotations

import json
import logging
import math
import os
import re
import tempfile
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional

from .backend import ARRIVED, LOCALIZATION_LOST, PLANNING_FAILED, NavigationError, Reading, Step

log = logging.getLogger(__name__)

MAP_FRAME, ODOM_FRAME = "map", "odom"   # 对方路线节点的 map_frame、odom_frame 参数的默认值
ACTIVE = ("planning", "global", "local")
BODY_MAX_AGE_S = 1.0        # 机身位姿这么旧：栈没在跑
BODY_STALL_S = 3.0          # 在走的路线上位姿断这么久才算栈没了；短断只停交速度
LOCALIZATION_MAX_AGE_S = 2.0   # 定位状态这么旧当作没定位（对方路线节点自己的门限是 1 s，发布频率没量过）
VELOCITY_MAX_AGE_S = 0.3    # 控制器的速度这么旧就不交（100 Hz）
VELOCITY_AHEAD_S = 0.2      # 速度的时刻比这一拍的 now 晚这么多以内照常交：回调线程在后端线程取了 now 以后才收到的
GOAL_ACK_S = 1.5            # 发了目标这么久路线状态没动：对方没收（map 目标多半是定位不新鲜）
GOAL_SENDS = 4  # map 目标对方没收时一共发这么多次，隔 GOAL_ACK_S 一次；都没收才报 goal_rejected（见说明「目标」）
VELOCITY_LINGER_S = 2.0     # 清目标后再听这么久控制器的速度：moving() 要看它停没停
STILL_M_S, STILL_RAD_S = 0.05, 0.1   # 控制器的速度低于这些算没在驱动（原地目标收下以后不看，见 moving）
ARRIVE_M = 0.4  # 对方的 completed 靠不住（见说明）：离目标这么近、停住 ARRIVE_STILL_S 就算到。要小于
# navigation.tolerance_m；config.py 的
# PCT_ARRIVE_M 照这个数查配置（后端不 import 别的模块，两处由 test_config 对着）
ARRIVE_STILL_S = 0.5
ARRIVE_STILL_M, ARRIVE_STILL_RAD = 0.03, 0.05   # 机身 ARRIVE_STILL_S 里挪得、转得比这少算停住了（控制器还出速度也算）
MARK_WINDOW_S, MARK_MIN_SAMPLES = 2.0, 10
MARK_MAX_SPREAD_M, MARK_MAX_YAW_SPREAD_RAD = 0.05, 0.1
MAX_NAME_CHARS = 20
JUMP_M, JUMP_MAX_SPEED_M_S = (
    0.3,
    3.0,
)  # 两次位姿之间挪得比 JUMP_M + 这个速度×间隔 还远是跳了
JUMP_RECOVER_S = 1.0        # 跳了以后这么久内回到跳之前的地方算毛刺
RESTART_GAP_S = 5.0         # 机身位姿断了这么久再来：导航栈重启过，发散的记录作废
RETRUST_STEADY_S = 2.0  # 跳了没回来以后：对方重新定位上、连着这么久定位着又没再跳，才重新信位姿（见说明「里程计重置」）
RELOCALIZE_GRACE_S = 5.0  # 须短于 navigation.no_progress_s，给原地重新定位留出时间。


_STATE_WORD = re.compile(r"[A-Za-z_]+")
_STATE_STAMP = re.compile(r"\btimestamp_ns=(\d+)\b")


def yaw_of(q) -> float:
    """四元数 (x, y, z, w) 的偏航角。"""
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def rotate(q, v) -> tuple[float, float, float]:
    """四元数 (x, y, z, w) 转向量 v。"""
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2.0 * (y * vz - z * vy), 2.0 * (z * vx - x * vz), 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)


@dataclass(frozen=True)
class Place:
    name: str
    x: float              # map 系，m
    y: float
    yaw: float            # 标的时候狗的朝向（rad）：navigation.face_on_arrival 开着时到点后转到这个朝向；核验只看距离
    recorded_at: str = ""
    spread_m: float = 0.0


class PlaceTable:
    """places.json：{"map": 地图名, "places": [{name, x, y, yaw, recorded_at, spread_m}, ...]}，按标的先后。

    每次 `load()` 看一眼文件的修改时间，变了才重读（runtime 20 Hz 问地名表）。文件不在是还没标过。"""

    def __init__(self, path: str | Path, map_name: str) -> None:
        self.path, self.map_name = Path(path), map_name
        self._stamp: Optional[tuple[int, int]] = None
        self._places: dict[str, Place] = {}
        self.problem: Optional[str] = None     # 表用不了的原因（换了地图、文件坏了）

    def load(self) -> dict[str, Place]:
        try:
            st = self.path.stat()
        except FileNotFoundError:
            self._stamp, self._places, self.problem = None, {}, None
            return {}
        except OSError as e:
            self.problem = f"地名表 {self.path} 读不了：{e}"
            return {}
        stamp = (st.st_mtime_ns, st.st_size)
        if stamp != self._stamp:
            self._stamp = stamp
            self._places, self.problem = self._read()
        return dict(self._places) if self.problem is None else {}

    def _read(self) -> tuple[dict[str, Place], Optional[str]]:
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            if raw.get("map") != self.map_name:
                return {}, (
                    f"地名表是在地图 {raw.get('map')!r} 上标的，现在用的是 {self.map_name!r}：地图换了，地名要重标"
                    f"（sudo ./run.sh ctl place rm / add，或者挪走 {self.path}）"
                )
            places = {}
            for p in raw["places"]:
                place = Place(str(p["name"]), float(p["x"]), float(p["y"]), float(p["yaw"]),
                              str(p.get("recorded_at", "")), float(p.get("spread_m", 0.0)))
                if not place.name or not _finite(place.x, place.y, place.yaw):
                    raise ValueError(f"地名 {place.name!r} 的坐标不对")
                places[place.name] = place
            return places, None
        except (ValueError, KeyError, TypeError, AttributeError) as e:
            return {}, f"地名表 {self.path} 坏了：{e}"

    def save(self, places: dict[str, Place]) -> None:
        """整份写：先写临时文件再改名，写到一半掉电不会留半个文件。"""
        body = {"map": self.map_name, "places": [
            {"name": p.name, "x": round(p.x, 3), "y": round(p.y, 3), "yaw": round(p.yaw, 3),
             "recorded_at": p.recorded_at, "spread_m": round(p.spread_m, 3)} for p in places.values()]}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".places-", dir=self.path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(body, f, ensure_ascii=False, indent=2)
                f.write("\n")
                f.flush()
                os.fsync(f.fileno())
            os.chmod(tmp, 0o644)
            os.replace(tmp, self.path)
        except BaseException:
            Path(tmp).unlink(missing_ok=True)
            raise
        self._stamp = None


class PctNavigator:
    """Navigator（backend.py）。`publish_goal(frame, x, y, yaw)` 发一个目标（时间戳由链路取 ROS 时钟）。"""

    name = "pct"

    def __init__(self, table: PlaceTable, publish_goal: Callable[[str, float, float, float], None],
                 clock: Callable[[], float] = time.monotonic, *,
                 exclusive: Callable[[], bool] = lambda: True) -> None:
        self.table, self.publish_goal, self.clock = table, publish_goal, clock
        self._exclusive = exclusive
        self._lock = threading.RLock()  # 模拟链路在 publish_goal 中同步回调 on_route_status
        self._localization: Optional[tuple[str, float]] = None      # (原文, 收到的时刻)
        self._alignment: Optional[tuple[tuple, tuple, float]] = None   # (t, q, 收到的时刻)
        self._alignment_source: Optional[tuple[int, float]] = None     # (源时刻 ns, 第一次收到这个时刻的时刻)，只进日志
        self._body: Optional[tuple[tuple, tuple, float]] = None        # odom 系 (位置, 姿态, 收到的时刻)
        self._history: deque = deque()                                # odom 系 (时刻, x, y, yaw)，标地名用
        self._velocity: Optional[tuple[float, float, float, float]] = None   # (时刻, vx, vy, wz)
        self._route: Optional[tuple[dict, float]] = None  # (路线状态, 收到的时刻)
        self._goal: Optional[dict] = None  # 我们的目标：place、baseline（发之前看到的 request_id）、sent_at、request_id
        self._hold: Optional[dict] = None    # 原地目标：wanted（要发还没发）、baseline、sent_at、request_id
        self._ack_until = -math.inf          # 取消时还有可能被接收的目标
        self._listen_until = -math.inf       # 到这个时刻之前要听控制器的速度
        self._jump: Optional[dict] = None    # 机身位姿跳了、还没跳回来：at、before（跳之前的位置）、size
        self._diverged: Optional[str] = None   # 跳了没回来：不信位姿的原因，对方重新定位上或者导航栈重启前一直在
        self._jumped_at: Optional[float] = None         # 最近一次跳变的时刻（认作发散以后再跳也记）
        self._localized_since: Optional[float] = None   # 定位状态最近一次从别的变成 LOCALIZED 的时刻
        self._aligned_at: Optional[float] = None        # map→odom 的值最近一次换的时刻（锁存的重放、原样重发不算）
        self._sink: Optional[Callable[[float, float, float, float], None]] = None   # relay_to 给的：逐条直通
        self._withheld: Optional[dict] = None   # 正在不转控制器的速度（出零）：since、reason
        self.withheld = 0                       # 这样的事有过几回
        self._relocalizing: Optional[dict] = None   # 在走的路线上定位掉了、还没回来：since、state
        self.relocalized = 0                        # 这样的事有过几回
        self.malformed = 0
        self.relay_errors = 0

    # ---- 消息（ROS 回调线程）----

    def on_localization(self, text: str, now: float) -> None:
        text = str(text)
        with self._lock:
            was = self._localization
            if text.startswith("LOCALIZED") and (was is None or not was[0].startswith("LOCALIZED")):
                self._localized_since = now     # 只认状态的转变；状态断了一阵又来不算重新定位
            self._localization = (text, now)

    def on_alignment(self, translation, rotation, now: float, stamp_ns: Optional[int] = None) -> None:
        if not _finite(*translation, *rotation):
            self.malformed += 1
            return
        with self._lock:
            value = (tuple(translation), tuple(rotation))
            if self._alignment is None or self._alignment[:2] != value:
                self._aligned_at = now
            self._alignment = (*value, now)
            if stamp_ns is not None and (self._alignment_source is None or self._alignment_source[0] != stamp_ns):
                self._alignment_source = (stamp_ns, now)   # 锁存的重放不算新的（对方也这样算）

    def on_body(self, position, orientation, now: float) -> None:
        if not _finite(*position, *orientation):
            self.malformed += 1
            return
        with self._lock:
            prev = self._body
            if prev is not None and now - prev[2] > RESTART_GAP_S:
                if self._diverged is not None:
                    log.info("机身位姿断了 %.0f s 又来了：导航栈重启过，重新信位姿", now - prev[2])
                self._jump = self._diverged = self._jumped_at = None
                self._history.clear()
                self._lose_route()
            elif prev is not None:
                self._check_jump(prev, tuple(position), now)
            self._body = (tuple(position), tuple(orientation), now)
            self._history.append((now, position[0], position[1], yaw_of(orientation)))
            while self._history and now - self._history[0][0] > MARK_WINDOW_S:
                self._history.popleft()

    def on_velocity(self, vx: float, vy: float, wz: float, now: float) -> None:
        if not _finite(vx, vy, wz):
            self.malformed += 1
            return
        with self._lock:
            self._velocity = (now, float(vx), float(vy), float(wz))
            goal = self._goal
            if goal is not None and (goal["foreign"] or goal["request_id"] is None
                                     or self._route[0]["state"] not in ACTIVE):
                return
            sink = self._sink if goal is not None else None
            trusted = self._jump is None and self._diverged is None and self._stack_running(now)
            if goal is not None:
                goal["velocity_seen"] = True
                if sink is not None:
                    self._note_withheld(None if trusted else self._distrust(now), now)
        if sink is None:
            return
        # 只直通已确认的活动路线。位姿不可信立即交零。sink 要拿 runtime 的锁，必须在锁外调。
        try:
            if trusted:
                sink(float(vx), float(vy), float(wz), now)
            else:
                sink(0.0, 0.0, 0.0, now)
        except Exception:  # noqa: BLE001 — 这是 ROS 的回调线程，抛出去订阅就全停了
            self.relay_errors += 1
            if self.relay_errors in (1, 100) or self.relay_errors % 10000 == 0:
                log.exception("直通一条速度出错（第 %d 次）", self.relay_errors)

    def relay_to(self, sink: Callable[[float, float, float, float], None]) -> None:
        """backend.py「逐条直通」。"""
        with self._lock:
            self._sink = sink

    def on_route_status(self, text: str, now: float) -> None:
        try:
            status = json.loads(text)
            if not isinstance(status, dict) or not isinstance(status.get("state"), str) \
                    or type(status.get("request_id")) is not int:
                raise ValueError(text[:80])
        except ValueError:
            self.malformed += 1
            return
        with self._lock:
            previous = self._route
            self._route = (status, now)
            # ROS 回调逐条转发速度，不能等工作线程下一拍才发现接管。
            request = self._goal or self._hold
            if request is None or request.get("foreign"):
                return
            rid = status["request_id"]
            if not self._exclusive():
                self._lose_route()
            elif request["request_id"] is not None:
                if rid != request["request_id"]:
                    self._lose_route()
            elif rid == request["baseline"]:
                if status["state"] in ACTIVE and previous[0]["state"] not in ACTIVE:
                    self._lose_route()  # 空闲变活动却没有新编号，无法认领
            elif not request.get("wanted") and rid == request["baseline"] + 1:
                request["request_id"] = rid
                self._velocity = None  # 确认前的控制器输出属于上一条路线
            else:
                self._lose_route()

    def _lose_route(self) -> None:
        if self._goal is not None:
            self._goal["foreign"] = True
        self._velocity = self._hold = None

    def listening(self, now: float) -> bool:
        """链路按这个开关控制器速度的订阅（100 Hz，只在要用的时候听）。"""
        with self._lock:
            return self._goal is not None or now < self._listen_until

    # ---- Navigator ----

    def places(self) -> list[str]:
        return list(self.table.load())

    def unavailable_reason(self) -> Optional[str]:
        places = self.table.load()
        if self.table.problem is not None:
            return self.table.problem
        if not places:
            return "还没有标过地名：遥控把狗带到地方停稳，sudo ./run.sh ctl place add <名字>"
        with self._lock:
            return self._reason(self.clock())

    def localized(self) -> Optional[bool]:
        """backend.py「原地找位置」：对方的监督节点自己会重新定位（见说明「重新定位」），换个朝向可能认得出。"""
        with self._lock:
            now = self.clock()
            if not self._stack_running(now):
                return None
            if self._pose_problem(now) is None:
                return self._localized(now)
            if self._diverged is None:
                return None      # 刚跳，还在等它跳回来：说不上
            # 跳了没回来（说明「里程计重置」）：对方自己也说没定位上、或者刚重新定位上还在等它稳住，是只差定位；
            # 对方照样报着跳之前的 LOCALIZED：说不上，原地转也没用
            return None if self._localized(now) and not self._fixed_after_jump() else False

    def distance_to(self, place: str) -> Optional[Reading]:
        target = self.table.load().get(place)
        if target is None:
            return None
        with self._lock:
            now = self.clock()
            pose = self._map_pose(now)
            if pose is None or self._pose_problem(now) is not None:
                return None
            x, y, yaw, at = pose
            source = "relocalization" if self._localized(now) else "vio_odometry"
        return Reading(math.hypot(target.x - x, target.y - y), source, True, at, wrap(target.yaw - yaw))

    def start(self, place: str) -> None:
        target = self.table.load().get(place)
        if target is None:
            raise NavigationError("unknown_place", f"地名表里没有「{place}」")
        with self._lock:
            now = self.clock()
            reason = self._reason(now) or self._pose_problem(now)
            if reason is not None:
                raise NavigationError("navigation_unavailable", reason)
            if self._route is None:
                raise NavigationError("navigation_not_ready", "收不到导航的路线状态，路线节点起来了吗")
            waiting = self._hold is not None and self._hold["request_id"] is None
            if self._goal or waiting or now < self._ack_until or self._residual(now) or not self._exclusive():
                raise NavigationError("foreign_goal", "导航目标被占用，请先交还导航控制权")
            self._velocity = None
            self._goal = dict(
                place=place,
                foreign=False,
                x=target.x,
                y=target.y,
                yaw=target.yaw,
                baseline=self._route[0]["request_id"],
                sent_at=now,
                sends=1,
                request_id=None,
                still_since=None,
            )
            self._hold = self._relocalizing = None
            self.publish_goal(MAP_FRAME, target.x, target.y, target.yaw)

    def step(self, now: float) -> Step:
        with self._lock:
            step, resend = self._step(now)
            if resend is not None:
                self.publish_goal(MAP_FRAME, *resend)
            return step

    def _step(self, now: float) -> tuple[Step, Optional[tuple[float, float, float]]]:
        """这一拍的结果，和要不要把目标再发一次（x, y, yaw）。拿着锁调。"""
        goal = self._goal
        if goal is None:
            return Step(), None
        if goal["foreign"] or not self._exclusive():
            self._lose_route()
            return Step(outcome="foreign_goal", message="导航目标可能已由别处接管，停止跟随"), None
        status = self._route[0]
        state = status["state"]
        pending = now - goal["sent_at"] <= GOAL_ACK_S
        if goal["request_id"] is None:
            if pending:
                return Step(), None
            seen = self._pairing(now)
            problem = self._reason(now) or self._pose_problem(now)
            if problem is None and goal["sends"] < GOAL_SENDS:
                log.warning("导航 %g s 没收「%s」这个目标（第 %d 次发的）：再发一次。我们这边看到的：%s",
                            GOAL_ACK_S, goal["place"], goal["sends"], seen)
                goal.update(sends=goal["sends"] + 1, sent_at=now)
                return Step(), (goal["x"], goal["y"], goal["yaw"])
            log.warning(
                "导航没收「%s」这个目标，发了 %d 次：不再发。我们这边看到的：%s", goal["place"], goal["sends"], seen
            )
            return Step(outcome="goal_rejected", message=(
                f"发了 {goal['sends']} 次、每次等 {GOAL_ACK_S:g} s，导航都没收这个目标（map 目标要新鲜的定位；"
                f"看导航的路线节点日志）" + (f"；{problem}" if problem else ""))), None
        problem = self._pose_problem(now)
        if self._diverged is not None:
            return Step(outcome=LOCALIZATION_LOST, message=problem), None
        gap = self._relocalizing_for(now)
        if gap is not None and gap > RELOCALIZE_GRACE_S:
            return Step(outcome=LOCALIZATION_LOST, message=(
                f"导航重新定位了 {gap:.0f} s 还没回来（最多等 {RELOCALIZE_GRACE_S:g} s）：请人用遥控带我走一走，"
                f"认出位置以后再去")), None
        if problem is not None or not self._stack_running(now):
            # 跳了还没回来，或者位姿断了一下（看不出跳没跳）：控制器的速度不交；断够 BODY_STALL_S 由 _reason 下线
            self._note_withheld(self._distrust(now), now)
            return Step(velocity=(0.0, 0.0, 0.0), stamp=now), None
        if state == "completed":
            return Step(velocity=(0.0, 0.0, 0.0), stamp=now, outcome=ARRIVED), None
        if state == "failed":
            return Step(outcome=PLANNING_FAILED, message=f"导航规划不出去「{goal['place']}」的路"
                                                         f"（{status.get('detail', '')}）"), None
        if state not in ACTIVE:
            return Step(
                outcome="route_cancelled", message=f"导航的路线状态变成了 {state}：{status.get('detail', '')}"
            ), None
        command = self._command(now)
        if self._near_and_still(goal, command, now):
            log.info(
                "离「%s」%.2f m、停住了：按定位判到点（导航的路线状态是 %s）", goal["place"], goal["near_m"], state
            )
            return Step(velocity=(0.0, 0.0, 0.0), stamp=now, outcome=ARRIVED, message="按定位判的到点"), None
        if command is None:
            if goal.get("velocity_seen") and self._velocity is not None:
                # 这个目标收到过控制器的速度、现在断了：这一拍出零（刚发目标、还没听到控制器的不算）
                age = now - self._velocity[0]
                self._note_withheld(
                    f"控制器的速度 {age:.2f} s 没来（超过 {VELOCITY_MAX_AGE_S:g} s 不转）"
                    if age > 0
                    else f"控制器的速度的时刻比这一拍晚 {-age:.2f} s（超过 {VELOCITY_AHEAD_S:g} s 不转）",
                    now,
                )
            return Step(), None
        self._note_withheld(None, now)
        return Step(velocity=command[1:], stamp=command[0], relay=self._sink is not None), None

    def cancel(self) -> None:
        with self._lock:
            now = self.clock()
            self._note_withheld(None, now)
            goal, self._goal, self._relocalizing = self._goal, None, None
            # 启动、退出和遥控接管也会走这里。没有已确认的本次目标就不改 PCT 路线。
            if goal is not None and not goal["foreign"]:
                if goal["request_id"] is None:
                    # 已发未确认的目标仍可能生效。确认窗口内不能立刻报告清理成功或发新目标。
                    self._ack_until = goal["sent_at"] + GOAL_ACK_S
                else:
                    self._hold = dict(wanted=True, baseline=goal["request_id"], sent_at=-math.inf, request_id=None)
            self._listen_until = now + VELOCITY_LINGER_S
        self._send_hold()

    def moving(self) -> bool:
        self._send_hold()
        with self._lock:
            now = self.clock()
            if self._goal is not None or now < self._ack_until:
                return True
            if not self._stack_running(now, RESTART_GAP_S):
                self._hold = None      # 栈没在跑：重启的规划器没有目标，没东西要清
                return False
            if not self._stack_running(now):
                # 位姿短暂中断时保留原地目标，避免恢复后把自己的路线误判成外部目标。
                return False
            hold = self._hold
            if hold is not None and hold["request_id"] is None:
                return True            # 原地目标还没发出去或者对方还没收：旧目标可能还在
            if hold is not None and self._route is not None and self._route[0]["request_id"] == hold["request_id"]:
                # 已确认原地目标。残余速度在 AI 档由闸门隔离，导航档仍可能驱动机身。
                return False
            if self._residual(now):
                return True            # 别处发了目标（RViz？）：规划器在导航档下会带着狗走
            command = self._command(now)
            return command is not None and not self._still(command)

    # ---- 标地名（操作员命令，经 worker 的线程调）----

    def mark_place(self, name: str) -> dict[str, Any]:
        name = name.strip() if isinstance(name, str) else ""
        if not name or len(name) > MAX_NAME_CHARS:
            raise NavigationError("invalid_name", f"地名要是 1～{MAX_NAME_CHARS} 个字")
        places = self.table.load()
        if self.table.problem is not None:
            raise NavigationError("place_table_unusable", self.table.problem)
        with self._lock:
            now = self.clock()
            if not self._localized(now):
                raise NavigationError("not_localized", "还没定位上（RViz 里定位要是绿的）：定位上了再标")
            problem = self._pose_problem(now)
            if problem is not None:
                raise NavigationError("pose_untrusted", problem)
            if self._body is None or now - self._body[2] > BODY_MAX_AGE_S:
                raise NavigationError("no_body_pose", "收不到机身位姿：导航栈在跑吗")
            t, q, _ = self._alignment
            samples = [(rotate(q, (x, y, 0.0)), a) for at, x, y, a in self._history if now - at <= MARK_WINDOW_S]
        if len(samples) < MARK_MIN_SAMPLES:
            raise NavigationError(
                "too_few_samples", f"最近 {MARK_WINDOW_S:g} s 只收到 {len(samples)} 个位姿，过一会儿再标"
            )
        xs = [p[0] + t[0] for p, _ in samples]
        ys = [p[1] + t[1] for p, _ in samples]
        yaws = [wrap(a + yaw_of(q)) for _, a in samples]
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        myaw = math.atan2(sum(map(math.sin, yaws)), sum(map(math.cos, yaws)))
        spread = max(math.hypot(x - mx, y - my) for x, y in zip(xs, ys))
        yaw_spread = max(abs(wrap(a - myaw)) for a in yaws)
        if spread > MARK_MAX_SPREAD_M or yaw_spread > MARK_MAX_YAW_SPREAD_RAD:
            raise NavigationError("not_still", f"狗在动（{MARK_WINDOW_S:g} s 里挪了 {spread:.2f} m、转了 "
                                               f"{math.degrees(yaw_spread):.0f}°）：停稳了再标")
        place = Place(name, mx, my, myaw, time.strftime("%Y-%m-%dT%H:%M:%S%z"), spread)
        old = places.get(name)
        places[name] = place
        self.table.save(places)
        log.info("标了地名「%s」：map (%.2f, %.2f) 朝向 %.0f°", name, mx, my, math.degrees(myaw))
        return {"name": name, "x": round(mx, 3), "y": round(my, 3), "yaw_deg": round(math.degrees(myaw), 1),
                "spread_m": round(spread, 3), "replaced": None if old is None else {"x": old.x, "y": old.y}}

    def forget_place(self, name: str) -> dict[str, Any]:
        places = self.table.load()
        if self.table.problem is not None:
            raise NavigationError("place_table_unusable", self.table.problem)
        if name not in places:
            raise NavigationError("unknown_place", f"地名表里没有「{name}」")
        del places[name]
        self.table.save(places)
        return {"name": name}

    def list_places(self) -> dict[str, Any]:
        """报告定位、标定地点和最近一次路线回执。回执是保留消息，不能用于判断进程存活。"""
        places = self.table.load()
        with self._lock:
            now = self.clock()
            loc, localized, pose = self._localization, self._localized(now), self._map_pose(now)
            problem = self._pose_problem(now)
            route = None
            if self._route:
                status = self._route[0]
                route = {"state": status["state"], "request_id": status["request_id"],
                         "hold": self._hold is not None and self._hold["request_id"] == status["request_id"]}
            if not self._stack_running(now):
                problem = problem or "未收到新鲜的机身里程计"
        here = None if pose is None else {"x": round(pose[0], 3), "y": round(pose[1], 3),
                                          "yaw_deg": round(math.degrees(pose[2]), 1)}
        return {"map": self.table.map_name, "problem": self.table.problem, "file": str(self.table.path),
                "localization": {"localized": localized, "state": None if loc is None else loc[0],
                                 "age_s": None if loc is None else round(now - loc[1], 1)},
                "here": here, "pose_problem": problem,
                "route": route,
                "places": [{"name": p.name, "x": p.x, "y": p.y, "yaw_deg": round(math.degrees(p.yaw), 1),
                            "recorded_at": p.recorded_at,
                            "distance_m": None if pose is None else round(math.hypot(p.x - pose[0], p.y - pose[1]), 2)}
                           for p in places.values()]}

    # ---- 内部（拿着锁调）----

    def _reason(self, now: float) -> Optional[str]:
        if not self._stack_running(now, BODY_STALL_S if self._goal is not None else BODY_MAX_AGE_S):
            return "导航栈没在跑：收不到机身位姿（要先在狗上起导航）"
        self._pose_problem(now)     # 跳了没回来的在这里认作发散；还在等跳回来的不下线（step 不交速度）
        if self._diverged is not None:
            return self._diverged
        gap = self._relocalizing_for(now)
        if gap is not None and gap <= RELOCALIZE_GRACE_S:
            return None      # 在走的路线上：定位刚掉先等一会儿，这里不下线（见说明「重新定位」）
        if not self._localized(now):
            return f"还没定位上（{self._state_word()}）：请人用遥控带我走一走，地图上认出位置以后才能去地名"
        return None

    def _state_word(self) -> str:
        if self._localization is None:
            return "没有定位状态"
        return (self._localization[0].split() or ["空"])[0].rstrip(":")

    def _relocalizing_for(self, now: float) -> Optional[float]:
        """在走的路线上定位不是 LOCALIZED 已经多久（s）；没有目标、或者定位着，是 None。起止各记一条日志。"""
        gap = self._relocalizing
        if self._goal is None:
            self._relocalizing = None
            return None
        if self._localized(now):
            if gap is not None:
                self._relocalizing = None
                log.warning("定位回来了：导航重新定位用了 %.1f s，路线接着走（第 %d 回）", now - gap["since"],
                            self.relocalized)
            return None
        if gap is None:
            self.relocalized += 1
            gap = self._relocalizing = dict(since=now, state=self._state_word())
            log.warning("导航在重新定位（定位状态 %s）：路线留着，%g s 内没回来按定位丢了交回去（第 %d 回）",
                        gap["state"], RELOCALIZE_GRACE_S, self.relocalized)
        return now - gap["since"]

    def _check_jump(self, prev, position, now: float) -> None:
        """on_body 里调：和上一个位姿比，记下跳变、认出跳回来的毛刺。"""
        size = math.dist(position, prev[0])
        jumped = size > JUMP_M + JUMP_MAX_SPEED_M_S * max(0.0, now - prev[2])
        jump = self._jump
        if jump is not None and self._diverged is None \
                and math.dist(position, jump["before"]) <= JUMP_M + JUMP_MAX_SPEED_M_S * (now - jump["at"]):
            log.warning("机身位姿跳了 %.1f m，%.2f s 后跳回来了（毛刺）", jump["size"], now - jump["at"])
            self._jump = self._jumped_at = None
            self._history.clear()    # 窗口里有跳出去的位姿：标地名重新攒
            return
        if not jumped:
            return
        self._jumped_at = now        # 还没回来又跳、认作发散以后再跳：对方要在这之后重新定位才算
        if jump is None:
            self._jump = dict(at=now, before=prev[0], size=size)
            log.warning("机身位姿 %.2f s 里跳了 %.1f m：先不交速度", now - prev[2], size)

    def _fixed_after_jump(self) -> bool:
        """最后一次跳变之后，对方的定位状态从别的变成过 LOCALIZED。"""
        return (self._jumped_at is not None and self._localized_since is not None
                and self._localized_since > self._jumped_at)

    def _relocalized_after_jump(self, now: float) -> bool:
        """跳了没回来以后能不能重新信位姿（说明「里程计重置」）：最后一次跳变之后对方重新定位上了、map→odom 也换过，
        之后连着 RETRUST_STEADY_S 定位着、没再跳。"""
        return (self._fixed_after_jump() and self._localized(now)
                and self._aligned_at is not None and self._aligned_at > self._jumped_at
                and now - self._localized_since >= RETRUST_STEADY_S)

    def _pose_problem(self, now: float) -> Optional[str]:
        """位姿现在不能信的原因：跳了还没回来，或者发散了。跳了 JUMP_RECOVER_S 还没回来在这里认作发散；发散以后
        对方重新定位上了也在这里重新信。"""
        jump = self._jump
        if jump is not None and self._diverged is None and now - jump["at"] > JUMP_RECOVER_S:
            self._diverged = (f"机身位姿跳了 {jump['size']:.1f} m、{JUMP_RECOVER_S:g} s 内没跳回来（导航的里程计重置了"
                              "或者发散了），现在的位置不可信：等导航重新认出位置（原地找位置，或者请人用遥控带我走一走）；"
                              "一直认不出来要人把狗站稳、在狗上重启导航栈")
            log.error("%s", self._diverged)
        if self._diverged is not None and self._relocalized_after_jump(now):
            log.warning("机身位姿跳了 %.1f m 以后导航重新定位上了（跳后 %.0f s，定位着 %.1f s 没再跳）：重新信位姿",
                        jump["size"] if jump else float("nan"), now - self._jumped_at, now - self._localized_since)
            self._jump = self._diverged = self._jumped_at = None
            self._history.clear()    # 窗口里有换原点之前的位姿：标地名重新攒
        if self._diverged is not None:
            return self._diverged
        if self._jump is not None:
            return f"机身位姿刚跳了 {self._jump['size']:.1f} m，等它跳回来"
        return None

    def _distrust(self, now: float) -> str:
        """现在为什么不转控制器的速度（位姿这一边的原因）。"""
        if self._diverged is not None:
            return "机身位姿发散了"
        if self._jump is not None:
            return f"机身位姿跳了 {self._jump['size']:.1f} m、还没跳回来"
        if self._body is None:
            return "还没收到机身位姿"
        return f"机身位姿 {now - self._body[2]:.2f} s 没来（超过 {BODY_MAX_AGE_S:g} s 不转）"

    def _note_withheld(self, reason: Optional[str], now: float) -> None:
        """记录导航速度被抑制的起止。reason 为 None 表示恢复转发。
        只在开始和结束各记一条；回数多了以后每 50 回记一次，免得位姿一直断断续续时刷屏。"""
        held = self._withheld
        if reason is None:
            if held is None:
                return
            self._withheld = None
            if self.withheld <= 50 or self.withheld % 50 == 0:
                log.warning("又照常转导航的速度了：停转了 %.2f s（%s；第 %d 回）", now - held["since"], held["reason"],
                            self.withheld)
        elif held is None:
            self.withheld += 1
            self._withheld = dict(since=now, reason=reason)
            if self.withheld <= 50 or self.withheld % 50 == 0:
                log.warning("不转导航的速度、出零：%s（第 %d 回）", reason, self.withheld)

    def _pairing(self, now: float) -> str:
        """定位状态和 map→odom 各自的源时刻、多久前收到的：对方收 map 目标要两个时刻相同、都在 1 s 内（见说明
        「目标」）。只进日志，用来看对方为什么没收。"""
        loc, source = self._localization, self._alignment_source
        stamp = None
        if loc is None:
            state = "没有定位状态"
        else:
            word, found = _STATE_WORD.match(loc[0]), _STATE_STAMP.search(loc[0])
            stamp = int(found.group(1)) if found else None
            state = (f"定位状态 {word.group(0) if word else '空'}，源时刻 {stamp if stamp is not None else '没带'}，"
                     f"{now - loc[1]:.2f} s 前收到")
        if self._alignment is None:
            alignment = "没有 map→odom"
        elif source is None:
            alignment = f"map→odom {now - self._alignment[2]:.2f} s 前收到，没带源时刻"
        else:
            alignment = f"map→odom 源时刻 {source[0]}，{now - source[1]:.2f} s 前换的"
        differ = stamp is not None and source is not None and stamp != source[0]
        return f"{state}；{alignment}" + ("；两个时刻不一样" if differ else "")

    def _stack_running(self, now: float, max_age: float = BODY_MAX_AGE_S) -> bool:
        return self._body is not None and now - self._body[2] <= max_age

    def _localized(self, now: float) -> bool:
        loc = self._localization
        return (loc is not None and now - loc[1] <= LOCALIZATION_MAX_AGE_S and loc[0].startswith("LOCALIZED")
                and self._alignment is not None)

    def _map_pose(self, now: float) -> Optional[tuple[float, float, float, float]]:
        """机身在 map 系的 (x, y, yaw, 时刻)：odom 位姿过一遍最近的 map→odom（丢了定位时对方也留着最后一个）。"""
        if self._body is None or self._alignment is None or now - self._body[2] > BODY_MAX_AGE_S:
            return None
        (px, py, pz), bq, at = self._body
        t, q, _ = self._alignment
        x, y, _ = rotate(q, (px, py, pz))
        return x + t[0], y + t[1], wrap(yaw_of(bq) + yaw_of(q)), at

    def _command(self, now: float):
        v = self._velocity
        return v if v is not None and -VELOCITY_AHEAD_S <= now - v[0] <= VELOCITY_MAX_AGE_S else None

    @staticmethod
    def _still(command) -> bool:
        _, vx, vy, wz = command
        return math.hypot(vx, vy) < STILL_M_S and abs(wz) < STILL_RAD_S

    def _near_and_still(self, goal: dict, command, now: float) -> bool:
        """离目标 ARRIVE_M 内，控制器不驱动了或者机身没在挪，连着 ARRIVE_STILL_S。"""
        pose = self._map_pose(now)
        near = None if pose is None else math.hypot(goal["x"] - pose[0], goal["y"] - pose[1])
        if near is None or near > ARRIVE_M \
                or (command is not None and not self._still(command) and not self._body_still(now)):
            goal["still_since"] = None
            return False
        goal["near_m"] = near
        if goal["still_since"] is None:
            goal["still_since"] = now
        return now - goal["still_since"] >= ARRIVE_STILL_S

    def _body_still(self, now: float) -> bool:
        """用 odom 检查最近 ARRIVE_STILL_S 内机身是否停稳，控制器到点后可能仍有残余速度。"""
        recent = [h for h in self._history if now - h[0] <= ARRIVE_STILL_S]
        if len(recent) < 2 or recent[-1][0] - recent[0][0] < ARRIVE_STILL_S / 2:
            return False
        _, x, y, a = recent[-1]
        return all(math.hypot(x - hx, y - hy) <= ARRIVE_STILL_M and abs(wrap(a - ha)) <= ARRIVE_STILL_RAD
                   for _, hx, hy, ha in recent)

    def _residual(self, now: float) -> bool:
        """对方手里有不是我们原地目标的、还在走的路线（我们的目标已经交还了，或者别处发的）。"""
        if self._route is None or not self._stack_running(now):
            return False
        status = self._route[0]
        if status["state"] not in ACTIVE:
            return False
        return (
            self._hold is None or self._hold["request_id"] is None or status["request_id"] != self._hold["request_id"]
        )

    def _send_hold(self) -> None:
        """只在目标编号没有变化、仍独占发布权时重试原地目标。"""
        with self._lock:
            now, hold = self.clock(), self._hold
            if hold is None or hold["request_id"] is not None:
                return
            if not self._exclusive():
                self._lose_route()
                return
            if not hold["wanted"] and now - hold["sent_at"] <= GOAL_ACK_S:
                return
            if self._body is None or now - self._body[2] > BODY_MAX_AGE_S or self._route is None:
                return
            (x, y, _), q, _ = self._body
            hold.update(wanted=False, sent_at=now)
            self.publish_goal(ODOM_FRAME, x, y, yaw_of(q))


class RosPctLink:
    """把 PctNavigator 接到 rclpy：订阅对方的话题喂给它，替它发目标。要先 go2.ros.init()（app.build 做了）。

    QoS 照对方路线节点的订阅：路线状态、定位状态、map→odom 是可靠 + 锁存；机身位姿、控制器的速度用尽力而为
    （对可靠、尽力而为的发布者都能配上）；目标用可靠、不锁存（对方是 volatile 订阅）。"""

    def __init__(self, topics, table: PlaceTable, clock: Callable[[], float] = time.monotonic,
                 node_name: str = "go2_runtime_navigation") -> None:
        import rclpy
        from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from std_msgs.msg import String

        self.topics, self.clock = topics, clock
        self._PoseStamped, self._Twist = PoseStamped, Twist
        self.node = rclpy.create_node(node_name)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        volatile = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self._sensor = qos_profile_sensor_data
        self._goals = self.node.create_publisher(PoseStamped, topics.goal, volatile)
        self.navigator = PctNavigator(
            table, self._publish_goal, clock, exclusive=lambda: self.node.count_publishers(topics.goal) == 1
        )
        nav = self.navigator
        self.node.create_subscription(String, topics.route_status,
                                      lambda m: nav.on_route_status(m.data, self.clock()), latched)
        self.node.create_subscription(String, topics.localization_state,
                                      lambda m: nav.on_localization(m.data, self.clock()), latched)
        self.node.create_subscription(TransformStamped, topics.map_to_odom, self._on_alignment, latched)
        self.node.create_subscription(Odometry, topics.body_odom, self._on_body, self._sensor)
        self._velocity_sub = None
        self.node.create_timer(0.2, self._listen)
        # 自己的执行器线程（不借 go2/ 的：导航后端不碰 go2 的 link，tests/test_architecture.py）
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)

        def spin() -> None:
            try:
                self._executor.spin()
            except ExternalShutdownException:   # 退出时上下文先关掉，正常
                pass

        threading.Thread(target=spin, name="rclpy-navigation", daemon=True).start()

    def _on_alignment(self, m) -> None:
        t, r = m.transform.translation, m.transform.rotation
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        self.navigator.on_alignment((t.x, t.y, t.z), (r.x, r.y, r.z, r.w), self.clock(), stamp or None)

    def _on_body(self, m) -> None:
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.navigator.on_body((p.x, p.y, p.z), (q.x, q.y, q.z, q.w), self.clock())

    def _on_velocity(self, m) -> None:
        self.navigator.on_velocity(m.linear.x, m.linear.y, m.angular.z, self.clock())

    def _listen(self) -> None:
        """控制器 100 Hz 一直发：只在导航动作和清目标后的一小段听（rclpy 收 100 Hz 约占一个核的一成，旧边车量的）。"""
        want = self.navigator.listening(self.clock())
        if want and self._velocity_sub is None:
            self._velocity_sub = self.node.create_subscription(self._Twist, self.topics.velocity, self._on_velocity,
                                                               self._sensor)
        elif not want and self._velocity_sub is not None:
            sub, self._velocity_sub = self._velocity_sub, None
            self.node.destroy_subscription(sub)

    def _publish_goal(self, frame: str, x: float, y: float, yaw: float) -> None:
        msg = self._PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), 0.0
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        self._goals.publish(msg)
        log.info("发目标：%s (%.2f, %.2f) 朝向 %.0f°", frame, x, y, math.degrees(yaw))

    def close(self) -> None:
        try:
            self._executor.shutdown()
            self.node.destroy_node()
        except Exception:  # noqa: BLE001 — 退出时别拦住后面的关闭
            pass
