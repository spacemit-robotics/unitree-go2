"""导航后端的接口：runtime 和导航模块（全局路径规划、重定位、局部避障）之间的窄接口。

导航栈独立运行。要支持其他导航栈，实现 `Navigator` 后在 app.py 的 build() 按 `navigation.backend` 选择。
能力描述、动作生命周期、闸门和停止核验由 actions/navigate.py、body.py 和 safety/ 提供。

速度只经 runtime 出去（S-1 唯一出口）：
- 后端不直接驱动狗。这一拍的速度由 `step()` 交给 runtime，runtime 经闸门（safety/gate.py）和
  safety/output.py 发到 /cmd_vel_ai；锁存、闸门关、epoch 变、命令过期（`Step.stamp` 早于 0.3 s）、非有限值都出零，
  其余按本体限幅裁剪。后端不能拿 go2 的 link，不能往 /cmd_vel_ai、/cmd_vel 发布，不能调 /go2/set_mode
  （tests/test_architecture.py 查调用和 import）。
- PCT/SCAN 的速度默认来自 /navigation/cmd_vel。只在 Go2 已明确交接给 AI、导航档关闭时经闸门转发。
- 收到其他来源的目标时（例如 RViz），停止转发速度，`step()` 报 foreign_goal，本次动作结束。
  只能取消本次已确认的目标，不能覆盖其他程序的路线。
- 逐条直通（可选）：对方的控制器发得比节拍快的（pct 100 Hz，节拍 20 Hz），适配器实现 `relay_to(sink)`。runtime 给的
  `sink(vx, vy, wz, stamp)` 里面是闸门和出口（safety/output.py 的 relay），适配器不知道也不用管；它在自己的回调线程里
  只在当前目标已确认且仍在执行时调用 sink（位姿不可信、栈没在跑时交零），`step()` 照常交这一拍的速度和进度并把
  `Step.relay` 置真。置真的那几拍 runtime 准它直通、自己不再发；`step()` 没给速度、给的是停（relay 为假）或者动作
  结束时，runtime 出零并撤掉许可，之后 sink 什么都不发。不实现 `relay_to` 的照旧每拍经 `step()` 交一条。

停止和取消（S-2、S-3）：
- `cancel()` 幂等地清理自己的目标。取消、停止、租约过期、遥控接管、到点、失败时都会调用。
- `moving()` 回答"后端自己还有没有在驱动的运动来源"：还持有目标、或者最近还在出非零速度。它为真时动作的 `halted`
  不报真，停止的核实记进 failures，解锁被拒。拿不准就答真。
  对方的速度到不了机器人时才可以在它还出速度的情况下答假，而且要把前提写进 README 的「停止边界」：现在只有
  pct 这样（原地目标收下以后对方的控制器照样出速度，AI 档下 go2 节点不转发它；前提变了这条就不成立）。

原地找位置（可选，actions/navigate.py 的 Seeker）：
- 对方的栈自己会重新定位、换个朝向可能认得出位置的，适配器实现 `localized()`：True 是定位着；False 是除了没定位别的
  都好（栈在跑，这时 `unavailable_reason()` 说的就是没定位这一件事；对方重新定位上就能好的也算，比如 pct 的里程计
  重置）；None 是说不上（栈没在跑、位姿不可信而且对方自己不觉得没定位）。一时的 None（位姿刚跳）Seeker 会停着等
  SEEK_UNSURE_S，不当场结束。`step()` 交回 LOCALIZATION_LOST 而 `localized()` 是 False 时，navigate_place 不结束动作，
  先清目标、原地找一轮，认出来再 `start()` 同一个地名（actions/navigate.py「原地找位置」）。
- 实现了它，runtime 就多提供一个"原地找位置"的能力（每次转 90°、停一会儿，定位上了就停，最多一圈），`navigate_place`
  在只差定位时也照常接：先原地找位置，定位上了再设目标。转身的速度照样只经闸门出去，后端不参与。不实现的照旧：
  没定位就是不能用。

线程和时延：
- runtime 只在一个线程里调这些方法（navigation/worker.py），一个接一个，不会并发；每一轮（20 Hz）按顺序做
  设目标、清目标，再调 `moving`、`unavailable_reason`、`places`，有目标时调 `step`，在走的时候调 `distance_to`。
  适配器自己的线程（ROS 回调、网络）和这些调用之间要自己加锁。
- 每个方法都要很快返回（目标 ≤ 0.1 s）：不在调用里等网络往返、等规划结果，要等的放在适配器自己的线程里，这里只读
  缓存。`cancel()` 只把"清目标"发出去，清没清掉由 `moving()` 答。卡住超过 0.5 s，runtime 就当后端没响应：按在动
  算（停止记进 failures、解锁被拒）、能力下线、正在走的导航失败；节拍、停止、租约不受影响。
- 后端交来的 Step、Reading 类型不对，当作出错（navigation_error），读数当作没有。
- 时间戳（`Reading.at`、`Step.stamp`）用 runtime 的单调时钟：收到消息时取 `time.monotonic()`，不用消息头里的
  ROS 时间。
- runtime 起来时先清一次目标：上次留下的目标不会一直算运动来源、也不会把狗带走。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol

# step() 报的结果；None 是还在走
ARRIVED = "arrived"                    # 到了（后端自己的判断；runtime 停下后再用 distance_to 核验）
STUCK = "stuck"                        # 卡住了：一直出速度、走不动，或者局部避障找不到路
LOCALIZATION_LOST = "localization_lost"   # 定位丢了
PLANNING_FAILED = "planning_failed"    # 全局规划失败：规划不出路、地名在地图上找不到等


@dataclass(frozen=True)
class Reading:
    """从现在的位姿到某个地名的距离。"""

    distance_m: float
    source: str           # 读数从哪来，写进 action.end 的证据（例如 "relocalization"、"fake_localization"）
    closed_loop: bool     # 测得的（定位、重定位、传感器里程）为真；按下发的速度推算的为假，只能算开环
    at: float             # 测量时刻，runtime 的单调时钟；太旧的（actions/navigate.py READING_MAX_AGE_S）当作没有
    # 从现在的朝向转到标这个地名时的朝向要转多少（rad，逆时针为正，(-π, π]）；地名没记朝向、后端给不出是 None。
    # navigation.face_on_arrival 开着时，navigate_place 到点后按它原地转过去（actions/navigate.py「到点后的朝向」）
    yaw_error_rad: Optional[float] = None


@dataclass(frozen=True)
class Step:
    """一个节拍的结果：这一拍的速度和进度。"""

    # 机体系 (vx 前, vy 左, wz 逆时针)，m/s、rad/s，同 geometry_msgs/Twist 的 linear.x、linear.y、angular.z。
    # None 是这一拍没有命令，runtime 出零
    velocity: Optional[tuple[float, float, float]] = None
    stamp: Optional[float] = None   # 这条速度产生（收到）的时刻；None 当作刚产生
    # None 还在走；否则是上面四个结果之一，或者后端自己的失败原因（snake_case，原样进 action.end 的 code）
    outcome: Optional[str] = None
    message: str = ""               # 给人看的说明（中文），进 action.end 的 message
    relay: bool = False             # 这条速度后端正在逐条交给 relay_to 的 sink：runtime 这一拍准它直通、自己不发


class NavigationError(Exception):
    """后端拒绝（`start()` 设不了目标）。code 是 snake_case 的原因，进 action.end 的 code；message 给人看（中文）。"""

    def __init__(self, code: str, message: str = "") -> None:
        super().__init__(message or code)
        self.code, self.message = code, message


class Navigator(Protocol):
    """一个导航栈的适配器。语义和约定见模块说明。"""

    name: str   # 后端名，进诊断（status 的 x.navigation）

    def places(self) -> list[str]:
        """地名表：大脑只能说这些名字（navigate_place 的 input_schema enum）。地图换了可以变，runtime 推
        capabilities.changed；空表是还不知道（能力不提供）。"""

    def unavailable_reason(self) -> Optional[str]:
        """现在不能导航的原因（中文，给人看，例如"还没定位"、"规划器没起来"）；能用是 None。
        未定位、重定位还没收敛、栈没就绪都算不能用：能力下线、提交回 unavailable。"""

    def distance_to(self, place: str) -> Optional[Reading]:
        """从现在的位姿到 place 的距离；不知道是 None。不依赖有没有目标：清掉目标以后、取消以后也要能答，
        runtime 用它判 place_reached。地名记着朝向的，把离那个朝向差多少也带上（`Reading.yaw_error_rad`）。"""

    def start(self, place: str) -> None:
        """去 place：设目标、开始规划。不能去就抛 NavigationError（例如地名对不上、没定位）。
        进了走路档、闸门为这个动作开着以后才调；之后每个节拍调 step()。"""

    def step(self, now: float) -> Step:
        """每个节拍（20 Hz）调一次：交出这一拍的速度和进度。没有目标时交 Step()。"""

    def cancel(self) -> None:
        """取消并清掉目标，幂等。只发出去、不等确认，清没清掉看 moving()。"""

    def moving(self) -> bool:
        """后端自己还有没有在驱动的运动来源（还持有目标、或者最近还在出非零速度）。拿不准答真。"""

    # 可选：def relay_to(self, sink) -> None —— 见模块说明「逐条直通」。在 worker 的线程里调一次（runtime 起来时）。
    # 可选：def localized(self) -> Optional[bool] —— 见模块说明「原地找位置」。每一轮调一次。
