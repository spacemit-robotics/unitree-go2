"""帧文件：取到的 JPEG 写进 frames_dir，回复里给 `{"kind": "file", "path": …}`（contracts/envelope「引用」）。

- 先写同目录下的隐藏临时文件、再改名：大脑看到的路径要么没有、要么是完整的文件。不 fsync：帧放在 /run（tmpfs），
  断电丢了也无妨，大脑要长期留的会自己拷走。
- 文件名带 UTC 时间、这次启动的随机标记和序号：`front-20261105T040304.123Z-a1b2c3-000042.jpg`。重启后序号从 1
  重来，靠随机标记不撞名。
- 只留最近 keep 张，旧的删掉。新旧按这个进程写的先后算，不按墙钟或 mtime：板子没有 RTC，开机后墙钟会跳。
  起来时目录里已有的（上次启动留下的）算最旧的，按 mtime 排好接在前面；别人的文件（名字不像我们的）不动。
- 文件 0640：用运行目录的 setgid 组让 Omni Agent 只读访问。

只在相机的线程里用（worker.py），不加锁。
"""

from __future__ import annotations

import logging
import os
import re
import secrets
import time
from collections import deque
from typing import Callable

log = logging.getLogger(__name__)

NAME = re.compile(r"^[A-Za-z0-9_]+-\d{8}T\d{6}\.\d{3}Z-[0-9a-f]{6}-\d{6,}\.jpg$")
TEMP = re.compile(r"^\.[A-Za-z0-9_]+-\d{8}T\d{6}\.\d{3}Z-[0-9a-f]{6}-\d{6,}\.jpg\.tmp$")
FILE_MODE, DIR_MODE = 0o640, 0o750


class FrameStore:
    def __init__(self, directory: str, keep: int, *, wall: Callable[[], float] = time.time) -> None:
        self.dir = os.path.abspath(directory)   # 回复里的路径给别的进程用：要绝对路径
        self.keep = int(keep)
        self.wall = wall
        self.run = secrets.token_hex(3)
        self.seq = 0
        self._files: deque[str] = deque()        # 我们的帧文件，旧的在前
        self._adopted = False

    def prepare(self) -> None:
        """建目录；接上次启动留下的帧文件（算最旧的），清掉没改完名的临时文件，删到只剩 keep 张。
        起来时调一次；失败了（目录建不了）抛 OSError，下次 write 再试。"""
        if not os.path.isdir(self.dir):
            os.makedirs(self.dir, mode=DIR_MODE, exist_ok=True)
            os.chmod(self.dir, DIR_MODE)          # 权限不随 umask 收紧：大脑要进得去
        if self._adopted:
            return
        found = []
        with os.scandir(self.dir) as entries:
            for e in entries:
                if TEMP.match(e.name):
                    self._unlink(e.path)
                elif NAME.match(e.name) and e.is_file(follow_symlinks=False):
                    try:
                        found.append((e.stat(follow_symlinks=False).st_mtime_ns, e.name, e.path))
                    except FileNotFoundError:
                        pass
        self._files.extendleft(path for _, _, path in sorted(found, reverse=True))
        self._adopted = True
        self._prune()

    def write(self, view_id: str, data: bytes) -> str:
        """写一帧，回绝对路径。写不出去抛 OSError（不留临时文件）。"""
        self.prepare()
        self.seq += 1
        now = self.wall()
        stamp = time.strftime("%Y%m%dT%H%M%S", time.gmtime(now)) + f".{int(now * 1000) % 1000:03d}Z"
        name = f"{view_id}-{stamp}-{self.run}-{self.seq:06d}.jpg"
        path, tmp = os.path.join(self.dir, name), os.path.join(self.dir, f".{name}.tmp")
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, FILE_MODE)
        try:
            with os.fdopen(fd, "wb") as f:
                os.fchmod(f.fileno(), FILE_MODE)   # 不随 umask 收紧：大脑要读
                f.write(data)
            os.replace(tmp, path)
        except BaseException:
            self._unlink(tmp)
            raise
        self._files.append(path)
        self._prune()
        return path

    def files(self) -> list[str]:
        return list(self._files)

    def _prune(self) -> None:
        while len(self._files) > self.keep:
            self._unlink(self._files.popleft())

    @staticmethod
    def _unlink(path: str) -> None:
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass                                  # 大脑拷走后删了，或者别人清过
        except OSError as e:
            log.warning("删不掉旧的帧文件 %s：%s", path, e)
