"""runtime 这边的：把导航后端关在一个线程里（不是适配器，接新导航不用改它）。

对后端的调用全在这个线程里做，一个接一个：设目标、清目标按投递的顺序做，每一轮再问一遍能不能用、地名表、
还在不在动、这一拍的速度和到目标的距离，存成一份快照（`Sample`）。大脑问"现在在哪"（`locate`）、操作员标地名
（`operate`）也投递到这里做。节拍、停止、信封层只读快照、投递请求，
从不直接调后端：后端卡住（例如 cancel() 拿着自己的锁一直等）也卡不住它们（S-3、S-4、SC-13），
租约过期、遥控接管照常检测。

快照超过 STALE_S 没更新就是后端没响应：按在动算（停止的核实记进 failures、解锁被拒）、能力下线、
正在走的导航失败。后端交来的东西在这里查类型，不对的当作出错，不让它抛到节拍里。

`threaded=False` 时不起线程，由调用方一轮轮调 `cycle()`（测试按模拟时钟推）。
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional

from .backend import NavigationError, Reading, Step

log = logging.getLogger(__name__)

PERIOD_S = 0.05      # 一轮的间隔，和节拍一样
STALE_S = 0.5        # 快照这么旧：后端没响应
LOCATE_MAX_AGE_S, LOCATE_FUTURE_S = 2.0, 0.2   # 答"现在在哪"用的读数要这么新（和 actions/navigate.py 用读数的门限一样）


@dataclass(frozen=True)
class Sample:
    """一轮问到的后端状态。`at` 是这一轮问的时刻（runtime 的单调时钟）。"""
    at: float = -math.inf
    places: tuple = ()
    reason: Optional[str] = "还没问过导航模块"
    moving: bool = True
    cleared: int = 0                 # 做完了的清目标请求里最新的序号（moving 是在它之后问的）
    active: int = 0                  # 正在走的目标的请求序号；0 是没有目标
    step: Optional[Step] = None      # active 这个目标这一拍的结果
    watch: Optional[str] = None      # reading 是到哪个地名的
    reading: Optional[Reading] = None
    localized: Optional[bool] = None   # 后端的 localized()（backend.py「原地找位置」）；后端没有这个方法是 None


def _number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def step_problem(step) -> str:
    """后端交来的 Step 哪里不对；对的是空串。"""
    if not isinstance(step, Step):
        return f"不是 Step：{step!r}"
    v = step.velocity
    if v is not None and (not isinstance(v, (tuple, list)) or len(v) != 3
                          or not all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v)):
        return f"速度要是 (vx, vy, wz)：{v!r}"
    if step.stamp is not None and not _number(step.stamp):
        return f"stamp 要是数：{step.stamp!r}"
    if step.outcome is not None and not isinstance(step.outcome, str):
        return f"outcome 要是字符串：{step.outcome!r}"
    if not isinstance(step.message, str):
        return f"message 要是字符串：{step.message!r}"
    if not isinstance(step.relay, bool):
        return f"relay 要是布尔：{step.relay!r}"
    return ""


def reading_ok(r) -> bool:
    return (isinstance(r, Reading) and _number(r.distance_m) and r.distance_m >= 0 and _number(r.at)
            and isinstance(r.source, str) and isinstance(r.closed_loop, bool)
            and (r.yaw_error_rad is None or (_number(r.yaw_error_rad) and abs(r.yaw_error_rad) <= math.pi + 1e-6)))


class BackendWorker:
    def __init__(self, navigator, clock: Callable[[], float] = time.monotonic, *, threaded: bool = True) -> None:
        self.nav, self.clock = navigator, clock
        self.name = str(getattr(navigator, "name", "?"))
        self.seeks = callable(getattr(navigator, "localized", None))   # 后端支持「原地找位置」
        self._lock = threading.Lock()          # 只护请求和快照；拿着它从不调后端
        self._requests: list[tuple[str, int, Any]] = []
        self._results: dict[int, Optional[tuple[str, str]]] = {}   # 设目标的结果：None 是设上了
        self._answers: dict[int, tuple[bool, Any]] = {}   # 操作员命令的结果：(True, 值) 或 (False, (code, 说明))
        self._seq = 0
        self._cleared = 0
        self._active: tuple[int, str] | None = None
        self._watch: Optional[str] = None
        self._sample = Sample()
        self._last_error = ""
        self._wake = threading.Event()
        self._closed = threading.Event()
        if threaded:
            threading.Thread(target=self._run, name="navigation-backend", daemon=True).start()

    # ---- 投递（不阻塞）----

    def start(self, place: str) -> int:
        """投递"去 place"，回请求序号；结果看 start_result()。"""
        return self._post("start", place)

    def clear(self) -> int:
        """投递"取消并清掉目标"，回请求序号；清没清掉看 confirmed()。"""
        return self._post("clear", None)

    def operate(self, method: str, *args: Any) -> int:
        """投递一条操作员命令（标地名之类，后端可选的方法），回请求序号；结果看 answer()。和别的请求一样在这个线程里
        按顺序做，后端照样只在一个线程里被调。"""
        with self._lock:
            self._seq += 1
            self._requests.append(("operate", self._seq, (method, args)))
            token = self._seq
        self._wake.set()
        return token

    def answer(self, token: int):
        """操作员命令的结果：还没做是 None，否则 (True, 值) 或 (False, (code, 说明))。"""
        with self._lock:
            return self._answers.pop(token, None)

    def locate(self) -> int:
        """投递"现在离各个地名多远"（contracts/body「位置」），回请求序号；结果看 answer()，是 (True, 回复的 data)。"""
        return self._post("locate", None)

    def relay_to(self, sink: Callable[[float, float, float, float], None]) -> int:
        """投递"控制器每来一条速度就交给 sink"（backend.py「逐条直通」）；后端没有 relay_to 的什么也不做，
        照旧每拍经 step() 交一条。"""
        return self._post("relay", sink)

    def watch(self, place: Optional[str]) -> None:
        """之后每一轮读到这个地名的距离（None 不读）。"""
        with self._lock:
            self._watch = place

    def _post(self, kind: str, place: Optional[str]) -> int:
        with self._lock:
            self._seq += 1
            self._requests.append((kind, self._seq, place))
            token = self._seq
        self._wake.set()
        return token

    # ---- 读（不阻塞）----

    def sample(self) -> Sample:
        with self._lock:
            return self._sample

    def fresh(self, sample: Sample | None = None) -> bool:
        sample = sample or self.sample()
        return self.clock() - sample.at <= STALE_S

    def moving(self) -> bool:
        """后端还有没有在驱动的运动来源；没响应按在动算。"""
        s = self.sample()
        return s.moving or not self.fresh(s)

    def confirmed(self, token: int) -> bool:
        """序号 token 的清目标做完了，之后问到后端不在动（快照新鲜）。"""
        s = self.sample()
        return self.fresh(s) and s.cleared >= token and not s.moving

    def start_result(self, token: int):
        """设目标的结果：还没做是 None，设上了是 "ok"，不能去是 (code, 说明)。"""
        with self._lock:
            if token not in self._results:
                return None
            result = self._results.pop(token)
        return "ok" if result is None else result

    def close(self) -> None:
        self._closed.set()
        self._wake.set()

    # ---- 线程 ----

    def _run(self) -> None:
        while not self._closed.is_set():
            try:
                self.cycle()
            except Exception:  # noqa: BLE001 — 这个线程不能停；停了快照变旧，按没响应处理
                log.exception("导航后端的线程出错")
            self._wake.wait(PERIOD_S)
            self._wake.clear()

    def cycle(self) -> None:
        """一轮：按顺序做投递来的请求，再问一遍后端，存成快照。"""
        with self._lock:
            requests, self._requests = self._requests, []
        for kind, token, place in requests:
            if kind == "operate":
                answer = self._operate(*place)
                with self._lock:
                    self._answers[token] = answer
                continue
            if kind == "locate":
                answer = (True, self._locate())
                with self._lock:
                    self._answers[token] = answer
                continue
            if kind == "relay":
                relay_to = getattr(self.nav, "relay_to", None)
                if relay_to is not None:
                    self._call("设直通", lambda: relay_to(place))
                continue
            if kind == "clear":
                self._call("清目标", self.nav.cancel)
                with self._lock:
                    self._cleared, self._active = token, None
            else:
                result = self._start(place)
                with self._lock:
                    self._results[token] = result
                    if result is None:
                        self._active = (token, place)
        now = self.clock()
        moving = self._call("问还在不在动", lambda: bool(self.nav.moving()), True)
        reason = self._call("问能不能用", self.nav.unavailable_reason, "导航模块出错")
        if reason is not None:
            reason = str(reason) or "导航模块不能用"
        names = self._call("问地名表", self.nav.places, [])
        places = tuple(dict.fromkeys(n for n in names if isinstance(n, str) and n.strip())) \
            if isinstance(names, (list, tuple)) else ()
        localized = self._call("问定位上没有", self.nav.localized) if self.seeks else None
        if localized is not None and not isinstance(localized, bool):
            self._note(f"localized() 要回 True / False / None：{localized!r}")
            localized = None
        with self._lock:
            active, watch = self._active, self._watch
        step = self._step(now) if active is not None else None
        reading = None
        if watch is not None:
            reading = self._call("问到目标的距离", lambda: self.nav.distance_to(watch))
            if reading is not None and not reading_ok(reading):
                self._note(f"到目标的距离不对：{reading!r}")
                reading = None
        with self._lock:
            self._sample = Sample(at=now, places=places, reason=reason, moving=moving, cleared=self._cleared,
                                  active=0 if active is None else active[0], step=step, watch=watch,
                                  reading=reading, localized=localized)

    def _start(self, place: str):
        try:
            self.nav.start(place)
            return None
        except NavigationError as e:
            return (e.code, e.message)
        except Exception as e:  # noqa: BLE001
            log.exception("导航后端设目标出错")
            return ("navigation_error", f"导航模块出错：{e}")

    def _locate(self) -> dict[str, Any]:
        """contracts/body「位置」的回复：只有地名和直线距离，不给坐标。后端说不能用（没定位、栈没在跑、位姿不可信）
        或者一个新鲜的读数都没有，就是不知道自己在哪，原因照后端的话说。"""
        now = self.clock()
        reason = self._call("问能不能用", self.nav.unavailable_reason, "导航模块出错")
        if reason is not None:
            return {"known": False, "reason": str(reason) or "导航模块不能用", "places": []}
        names = self._call("问地名表", self.nav.places, [])
        places = []
        for name in dict.fromkeys(n for n in (names if isinstance(names, (list, tuple)) else ()) if isinstance(n, str)):
            reading = self._call("问到地名的距离", lambda name=name: self.nav.distance_to(name))
            if reading is not None and reading_ok(reading) and -LOCATE_FUTURE_S <= now - reading.at <= LOCATE_MAX_AGE_S:
                places.append({"place": name, "distance_m": round(float(reading.distance_m), 1)})
        if not places:
            return {"known": False, "reason": "现在读不到自己的位置", "places": []}
        places.sort(key=lambda p: p["distance_m"])
        return {"known": True, "places": places}

    def _operate(self, method: str, args: tuple) -> tuple[bool, Any]:
        fn = getattr(self.nav, method, None)
        if fn is None:
            return False, ("unsupported", f"导航后端 {self.name} 不支持 {method}")
        try:
            return True, fn(*args)
        except NavigationError as e:
            return False, (e.code, e.message)
        except Exception as e:  # noqa: BLE001
            log.exception("导航后端的 %s 出错", method)
            return False, ("navigation_error", f"导航模块出错：{e}")

    def _step(self, now: float) -> Step:
        try:
            step = self.nav.step(now)
        except Exception as e:  # noqa: BLE001
            self._note(f"节拍出错：{e}")
            return Step(outcome="navigation_error", message=f"导航模块出错：{e}")
        problem = step_problem(step)
        if problem:
            self._note(problem)
            return Step(outcome="navigation_error", message=f"导航模块交来的结果不对：{problem}")
        return step

    def _call(self, what: str, fn, default=None):
        try:
            return fn()
        except Exception as e:  # noqa: BLE001 — 后端的错不能让这个线程停
            self._note(f"{what}出错：{e}")
            return default

    def _note(self, problem: str) -> None:
        """后端的错记日志；同一条一直出只记一次，免得 20 Hz 刷屏。"""
        if problem != self._last_error:
            self._last_error = problem
            log.warning("导航后端：%s", problem)
