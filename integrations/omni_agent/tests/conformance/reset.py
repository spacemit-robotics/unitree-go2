"""仅重置本测试目录下的假驱动，每条契约用例从空闲状态开始。"""

from pathlib import Path

from go2_runtime.safety.latch import UNLATCHED, write_state

if __name__ == "__main__":
    write_state(Path(__file__).resolve().parent / "run/state/latch.json", UNLATCHED)
