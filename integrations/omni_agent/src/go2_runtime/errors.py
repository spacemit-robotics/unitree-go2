"""动作在派发前被拒：code 是 body/1 的拒绝码或更细的原因（由 body.py 归到 body/1 的码）。"""


class RuntimeRejected(Exception):
    def __init__(self, code: str):
        super().__init__(code)
        self.code = code


class NotInterruptible(Exception):
    """动作现在这个阶段停不下来（body/1 action.cancel 的 not_interruptible）：硬件要把它做完，没有能让它提前停下的
    命令可发。动作不结束、照常做完；remaining_s 是到它结束最长还要多久。"""

    def __init__(self, remaining_s: float, message: str):
        super().__init__(message)
        self.remaining_s, self.message = remaining_s, message
