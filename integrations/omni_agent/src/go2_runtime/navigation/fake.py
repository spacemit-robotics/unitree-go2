"""假导航后端：测试和 --test-mode 用，生产模式开不了（app.check）。

一个会走向地名的假规划器加一个假定位。位姿来自 `pose()`：测试里是假身体（safety/readiness.py 的 FakeTelemetry）
的真实位姿，它只跟着假 go2 真正收到的速度动。所以闸门出零时假狗不走、假导航也到不了：后端 → 闸门 → output →
假驱动 → 假身体 → 假定位，整条链都是真的，测的是 runtime 而不是假后端自己。

能注入的情况：未定位 / 定位丢了（`unlocalize`；`seekable=True` 是只差定位、原地找一找可能认得出的那种，
`relocalize_facing(yaw)` 让它转到某个朝向附近才认出来）、卡住（`inject("stuck")`，或者假身体真的走不动：一直出速度、
STUCK_S 内没挪动 STUCK_M）、规划失败（`inject("planning_failed")`）、清目标慢（`clear_delay_s`）、清不掉
（`inject("cancel_ignored")`）、清目标的调用拿着自己的锁不返回（`inject("cancel_hangs")`，之后别的方法也都卡在
这把锁上：适配器里最糟的情形）；`publish()` 扮演一直发速度的功能节点（测试口 node.publish，SC-11）。
"""

from __future__ import annotations

import math
import threading
import time
from typing import Callable, Iterable, Optional

from .backend import LOCALIZATION_LOST, PLANNING_FAILED, STUCK, ARRIVED, NavigationError, Reading, Step

CRUISE_M_S, MIN_M_S = 0.4, 0.15          # 闸门限幅 0.5 以内；太慢真狗的步态走不动
TURN_GAIN, TURN_MAX_RAD_S = 1.5, 0.6
TURN_IN_PLACE_RAD = 0.6                  # 朝向差这么多先原地转
ARRIVE_M = 0.15                          # 假规划器自己的到点半径
STUCK_S, STUCK_M = 3.0, 0.05
PUBLISHED_MAX_AGE_S = 0.3                # 假节点的命令这么久没更新就不算在发
FAULTS = ("stuck", "planning_failed", "cancel_ignored", "cancel_hangs")


def wrap(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


class FakeNavigator:
    name = "fake"

    def __init__(self, places: Iterable[tuple[str, float, float]], pose: Callable[[], dict],
                 clock: Callable[[], float] = time.monotonic, *, localized: bool = True) -> None:
        """places：(地名, x, y) 或 (地名, x, y, 标的朝向 rad)，和 pose() 同一个坐标系；pose()：{'x', 'y', 'yaw'}，
        假身体的真实位姿。"""
        places = [tuple(p) for p in places]
        self._places = {p[0]: (float(p[1]), float(p[2])) for p in places}
        self._yaws = {p[0]: float(p[3]) for p in places if len(p) > 3}
        self._pose, self.clock = pose, clock
        self._lock = threading.Lock()
        self.localization: Optional[str] = None if localized else "还没定位"   # 不能定位的原因；None 是定位着
        self.seekable = False                    # 没定位时：True 是只差定位（backend.py「原地找位置」）
        self._facing: Optional[tuple[float, float]] = None   # (朝向, 容差)：没定位时转到这个朝向附近就认出来
        self.faults: set[str] = set()
        self.clear_delay_s = 0.0                 # cancel 后过这么久目标才清掉（异步清目标的栈）
        self.goal: Optional[str] = None
        self.starts: list[str] = []
        self.cancels = 0
        self._clear_at: Optional[float] = None
        self._progress: Optional[tuple[float, float, float]] = None   # (时刻, x, y)：卡住判定
        self._published: Optional[tuple[float, float, float, float]] = None   # (时刻, vx, vy, wz)：假节点发的
        self._released = threading.Event()
        self._closed = threading.Event()

    # ---- 测试用 ----

    def unlocalize(self, reason: str = "还没定位", *, seekable: bool = False) -> None:
        with self._lock:
            self.localization, self.seekable, self._facing = reason, seekable, None

    def relocalize(self) -> None:
        with self._lock:
            self.localization = None

    def relocalize_facing(self, yaw: float, tolerance: float = 0.3) -> None:
        """没定位时，假身体转到 yaw 附近（rad）就认出位置。"""
        with self._lock:
            self._facing = (yaw, tolerance)

    def inject(self, fault: str, on: bool = True) -> None:
        if fault not in FAULTS:
            raise ValueError(f"不认识的故障 {fault}")
        if fault == "cancel_hangs" and not on:
            self._released.set()       # 先放开卡着的 cancel：它拿着锁
        with self._lock:
            (self.faults.add if on else self.faults.discard)(fault)
        if fault == "cancel_hangs" and on:
            self._released.clear()

    def where(self, place: str) -> tuple[float, float]:
        return self._places[place]

    def mark_heading(self, place: str, yaw: Optional[float]) -> None:
        """给地名记上标的朝向（rad）；None 是去掉（读数里不带朝向差）。"""
        with self._lock:
            if yaw is None:
                self._yaws.pop(place, None)
            else:
                self._yaws[place] = float(yaw)

    def publish(self, rate_hz: float, duration_s: float, command=(0.3, 0.0, 0.2)) -> None:
        """扮演一直发运动命令的功能节点（测试口 node.publish，SC-11）：在自己的线程里按 rate_hz 发 duration_s，
        发到的地方和规划器的输出一样，只有导航动作的节拍会读它、经闸门转发。不等发完就返回。"""
        period = 1.0 / max(1.0, float(rate_hz))

        def run() -> None:
            end = time.monotonic() + float(duration_s)
            while time.monotonic() < end and not self._closed.is_set():
                with self._lock:
                    self._published = (self.clock(), *command)
                time.sleep(period)

        threading.Thread(target=run, name="fake-nav-node", daemon=True).start()

    def close(self) -> None:
        self._closed.set()
        self._released.set()

    # ---- Navigator ----

    def places(self) -> list[str]:
        return list(self._places)

    def unavailable_reason(self) -> Optional[str]:
        with self._lock:
            return None if self.localization is None else f"假导航：{self.localization}"

    def localized(self) -> Optional[bool]:
        with self._lock:
            facing = self._facing if self.localization is not None else None
        if facing is not None and abs(wrap(self._pose()["yaw"] - facing[0])) <= facing[1]:
            self.relocalize()
        with self._lock:
            if self.localization is None:
                return True
            return False if self.seekable else None

    def distance_to(self, place: str) -> Optional[Reading]:
        with self._lock:
            if self.localization is not None or place not in self._places:
                return None
        pose, (x, y) = self._pose(), self._places[place]
        yaw = self._yaws.get(place)
        return Reading(math.hypot(x - pose["x"], y - pose["y"]), "fake_localization", True, self.clock(),
                       None if yaw is None else wrap(yaw - pose["yaw"]))

    def start(self, place: str) -> None:
        with self._lock:
            if place not in self._places:
                raise NavigationError("unknown_place", f"假导航的地图上没有「{place}」")
            if self.localization is not None:
                raise NavigationError(LOCALIZATION_LOST, f"假导航：{self.localization}")
            self.goal, self._clear_at, self._progress = place, None, None
            self.starts.append(place)

    def step(self, now: float) -> Step:
        with self._lock:
            self._settle_clear(now)
            published = self._published
            if published is not None and 0 <= now - published[0] <= PUBLISHED_MAX_AGE_S:
                return Step(velocity=published[1:], stamp=published[0])   # 功能节点的输出照原样交出去
            if self.goal is None:
                return Step()
            if self.localization is not None:
                return Step(outcome=LOCALIZATION_LOST, message=f"假导航：{self.localization}")
            if "planning_failed" in self.faults:
                return Step(outcome=PLANNING_FAILED, message="假规划器规划不出路")
            if "stuck" in self.faults:
                return Step(outcome=STUCK, message="假规划器卡住了")
            gx, gy = self._places[self.goal]
        pose = self._pose()
        dx, dy = gx - pose["x"], gy - pose["y"]
        distance = math.hypot(dx, dy)
        if distance <= ARRIVE_M:
            return Step(velocity=(0.0, 0.0, 0.0), stamp=now, outcome=ARRIVED)
        error = wrap(math.atan2(dy, dx) - pose["yaw"])
        wz = max(-TURN_MAX_RAD_S, min(TURN_MAX_RAD_S, TURN_GAIN * error))
        vx = 0.0 if abs(error) > TURN_IN_PLACE_RAD else max(MIN_M_S, min(CRUISE_M_S, distance))
        if self._stuck(now, pose, vx):
            return Step(outcome=STUCK, message=f"假规划器 {STUCK_S:.0f} s 没走动")
        return Step(velocity=(vx, 0.0, wz), stamp=now)

    def cancel(self) -> None:
        with self._lock:
            if "cancel_hangs" in self.faults:
                self._released.wait()      # 拿着锁卡住：moving()、step() 等也都卡在这把锁上
            self.cancels += 1
            if "cancel_ignored" in self.faults or self.goal is None:
                return
            if self._clear_at is None:
                self._clear_at = self.clock() + self.clear_delay_s
            self._settle_clear(self.clock())

    def moving(self) -> bool:
        with self._lock:
            now = self.clock()
            self._settle_clear(now)
            published = self._published
            publishing = (published is not None and 0 <= now - published[0] <= PUBLISHED_MAX_AGE_S
                          and any(v != 0.0 for v in published[1:]))
            return self.goal is not None or publishing

    # ---- 内部 ----

    def _settle_clear(self, now: float) -> None:
        """拿着锁调：清目标的时刻到了就清掉。"""
        if self._clear_at is not None and now >= self._clear_at and "cancel_ignored" not in self.faults:
            self.goal, self._clear_at = None, None

    def _stuck(self, now: float, pose: dict, vx: float) -> bool:
        """一直在往前出速度，STUCK_S 内没挪动 STUCK_M：走不动了（假身体被 effects.set deviate 卡住时）。"""
        last = self._progress
        if vx <= 0.0 or last is None or math.hypot(pose["x"] - last[1], pose["y"] - last[2]) >= STUCK_M:
            self._progress = (now, pose["x"], pose["y"])
            return False
        return now - last[0] > STUCK_S
