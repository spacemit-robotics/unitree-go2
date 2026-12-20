"""停止锁存（S-3、S-5、S-6）。

锁存立即生效，落盘另起线程、不等它；重启后照旧，状态文件缺失或读不出按锁存；解锁先落盘、再生效。
"""

from __future__ import annotations

import json
import os
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any

UNLATCHED = {"latched": False, "reason": None, "since": None}
RUNNING = {**UNLATCHED, "session_open": True}


def wall() -> str:
    """RFC 3339 墙钟时间，带时区。"""
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def write_state(path: Path, state: dict[str, Any]) -> None:
    """先写临时文件再改名，断电时不会留下半个文件。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(state, f, ensure_ascii=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    directory = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


class Latch:
    def __init__(self, path: Path) -> None:
        self.path = path
        self._io = threading.Lock()
        self._state = threading.Lock()
        self.revision = 0
        self.stall = threading.Event()   # 测试口 storage.stall：置位时落盘卡住
        self.state = self._load()

    def _load(self) -> dict[str, Any]:
        try:
            saved = json.loads(self.path.read_text(encoding="utf-8"))
            if not isinstance(saved.get("latched"), bool):
                raise ValueError("latched")
            if not saved["latched"]:
                # 先在盘上撤销上次的解锁许可。即使下一次停止写盘失败，重启也不会放行。
                if saved.get("session_open", False) is not False:
                    return {"latched": True, "reason": "unclean_shutdown", "since": wall()}
                write_state(self.path, RUNNING)
            return {"latched": saved["latched"], "reason": saved.get("reason"), "since": saved.get("since")}
        except FileNotFoundError:
            return {"latched": True, "reason": "state_missing", "since": wall()}
        except (OSError, ValueError, AttributeError):
            return {"latched": True, "reason": "state_unreadable", "since": wall()}

    @property
    def latched(self) -> bool:
        return self.state["latched"]

    def trip(self, reason: str) -> None:
        """立即生效；已经锁存的保留原来的原因和时间。"""
        with self._state:
            self.revision += 1
            if not self.latched:
                self.state = {"latched": True, "reason": reason, "since": wall()}

    def persist(self) -> None:
        """把当前状态落盘；会阻塞，在线程里调。"""
        while self.stall.is_set():
            time.sleep(0.05)
        with self._io:
            if self.latched:
                write_state(self.path, dict(self.state))

    def clear(self, revision: int | None = None) -> None:
        """操作员解锁：先落盘，写不进去就抛 OSError、不解锁。"""
        if revision is None:
            revision = self.revision
        with self._io:
            if revision != self.revision:
                raise OSError("解锁期间有新的停止请求")
            write_state(self.path, RUNNING)
            with self._state:  # trip 从不等磁盘
                if revision != self.revision:
                    raise OSError("解锁期间有新的停止请求")
                self.state = dict(UNLATCHED)

    def finish(self) -> None:
        """仅在服务已关闭、空闲且正常退出时允许下次启动沿用解锁。"""
        with self._io:
            if not self.latched:
                write_state(self.path, UNLATCHED)
