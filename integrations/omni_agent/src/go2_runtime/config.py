"""运行配置：Go2 进程读取独立的 body.json。Omni Agent 仅需配置 body/1 套接字及访问组。

测试模式不在这里开：只认命令行的 --test-mode，本机配置开不了（contracts/body/testing.md：生产模式不能开测试口）。
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any

from .actions.skills import SKILL_IDS
from .safety.gate import VelocityLimits

# /go2/status 是 5 Hz：小于两个周期会在新鲜和过期之间来回跳
MIN_STATUS_MAX_AGE_S, MAX_STATUS_MAX_AGE_S = 0.4, 5.0
NAVIGATION_BACKENDS = ("none", "fake", "pct")   # 接新导航在这里加它的名字，app.build() 里构造它的适配器
PCT_ARRIVE_M = 0.4  # pct 适配器的到点半径，和 navigation/pct.py 的 ARRIVE_M 是同一个数：navigation.tolerance_m 要比它大
CAMERA_BACKENDS = ("none", "fake", "snapshot")   # 接别的相机来源在这里加名字，app.build_camera() 里构造它
ROS_NAME = re.compile(r"^/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*$")
UNIT_NAME = re.compile(r"^[A-Za-z0-9:_.\\@-]{1,200}\.(service|target|scope)$")


@dataclass(frozen=True)
class Topics:
    status: str = "/go2/status"
    set_mode: str = "/go2/set_mode"
    ai_agent_velocity: str = "/cmd_vel_ai"
    joint_states: str = "/joint_states"
    body_imu: str = "/go2/body_imu"


@dataclass(frozen=True)
class Place:
    """假导航的一个地名和它在假地图里的位置（假身体出发点是原点，朝 +x）。"""
    name: str
    x: float
    y: float


@dataclass(frozen=True)
class NavigationTopics:
    """PCT 后端的默认 ROS 话题。"""
    goal: str = "/move_base_simple/goal"
    # saved_map 的独立速度话题。只经输出闸门转发到 topics.ai_agent_velocity。
    velocity: str = "/navigation/cmd_vel"
    route_status: str = "/navigation/global_route_status"
    localization_state: str = "/navigation/localization_state"
    map_to_odom: str = "/navigation/map_to_odom"
    body_odom: str = "/planning/body_odom"


@dataclass(frozen=True)
class Navigation:
    """navigate_place（actions/navigate.py）。backend 为 none 不提供这个能力；fake 只能和 --test-mode 一起用；
    pct 接 导航栈（navigation/pct.py），地名表在 places_file，要写 map。"""
    backend: str = "none"
    places: tuple[Place, ...] = ()          # 只给假导航；pct 的地名表在 places_file，操作员标
    map: str = ""                           # pct：现场地图标识，地名表绑定到这张图
    places_file: str = ""                   # pct：地名表；空是 state_dir 下的 places.json
    topics: NavigationTopics = field(default_factory=NavigationTopics)
    tolerance_m: float = 0.5                # place_reached 的容差：停下时离目标这么近算到（旧边车 0.5 m）
    max_duration_s: float = 300.0           # 一次导航最长多久，超过按 timeout 失败
    no_progress_s: float = 30.0             # 这么久没接近目标 0.1 m 按 no_progress 失败（runtime 自己的看门狗）
    risk_class: str = "normal"              # normal：快脑能直接做；elevated：快脑不做，慢脑要确认
    # 到点、停稳以后原地转到标这个地名时的朝向（actions/navigate.py「到点后的朝向」）：true 是所有地名，
    # 一组地名是只有这几个（到了要对着什么看的地方；别的地名到了就到了，不转）
    face_on_arrival: Any = False


@dataclass(frozen=True)
class Follow:
    """follow_person（actions/follow.py）。跟随本身是运控的双目跟随，这里只有大脑这一侧的两项。"""
    risk_class: str = "normal"              # normal：说了就跟；elevated：快脑不做，慢脑要确认
    max_duration_s: float = 1800.0          # 一次最长跟多久，到了自己停下


@dataclass(frozen=True)
class Direct:
    """相机的所有者（导航栈）没在跑时，runtime 自己开相机取一张（camera/direct.py）。默认值是 go2 上的双目相机
    （左右目拼成一张 4000×1200 的 MJPEG）和导航栈 camera-live.json 里 left 那一路：裁 x=2080 起 1920×1200，出 640×400，
    和快照节点取到的是同一个视角。"""
    device: str                             # 相机设备，写 /dev/v4l/by-id/ 下不随插拔变的那个
    input_format: str = "mjpeg"
    width: int = 4000
    height: int = 1200
    fps: int = 30
    crop: tuple[int, int, int, int] = (2080, 0, 1920, 1200)   # x、y、宽、高
    output: tuple[int, int] = (640, 400)    # 宽、高
    lock: str = "/run/unitree-go2-agent/camera-direct.lock"   # 开相机时拿着；起导航的脚本先拿它再起导航


DIRECT_TIMEOUT_S = 4.0       # 写了 direct 没写 timeout_s 时用它：打开相机取一张约需  1.9–2.0 s
DIRECT_MIN_TIMEOUT_S = 3.0


@dataclass(frozen=True)
class Camera:
    """camera.views / camera.capture（camera/）。backend 为 none 没有视角、取图回 unsupported；fake 只能和 --test-mode
    一起用；snapshot 经 Trigger 调已有的快照节点，runtime 不打开相机。
    写了 direct：相机的所有者（owner_unit 这个 systemd 单元）没在跑时改由 runtime 自己开相机取一张，在跑时照旧。"""
    backend: str = "none"
    service: str = "/go2_runtime/camera/snapshot"   # 快照节点的 Trigger 服务
    ros_domain_id: int | None = None        # 快照节点（和相机）所在的 DDS domain；不写是 runtime 自己的
    frames_dir: str = "/run/unitree-go2-agent/frames"   # 帧文件写在这里，大脑（omni-agent 用户）读
    keep: int = 50                          # 只留最近这么多张，旧的删掉；大脑要长期留的自己拷走
    timeout_s: float = 1.5                  # 一次取图的总时限，超过回 not_ready
    owner_unit: str | None = None           # 相机所有者的 systemd 单元（导航栈的 navigation.service）；direct 要它
    direct: Direct | None = None


@dataclass(frozen=True)
class Config:
    socket: str
    socket_group: str | None = None   # 仅 body/1 允许按组访问。操作员和测试口仍为 0600。
    robot_id: str = "go2"
    # go2.launch.py 给每台狗一个 DDS domain。写了就用它加入 ROS，并和 /go2/status 报的对照，
    # 对不上是阻塞原因 ros_domain_mismatch；不写用环境变量 ROS_DOMAIN_ID
    ros_domain_id: int | None = None
    go2_robot: str | None = None            # /go2/status 的 robot；写了对不上是 go2_robot_mismatch
    state_dir: str = "/var/lib/unitree-go2-agent"
    operator_socket: str = "/run/unitree-go2-agent/operator.sock"
    operator_uids: tuple[int, ...] = (0,)   # 操作员入口只认这些用户（S-6）；大脑的 omni-agent 用户不在里面
    lease_ttl_s: float = 2.0
    go2_status_max_age_s: float = 0.8
    set_mode_timeout_s: float = 1.0
    limits: VelocityLimits = field(default_factory=VelocityLimits)
    topics: Topics = field(default_factory=Topics)
    navigation: Navigation = field(default_factory=Navigation)
    follow: Follow = field(default_factory=Follow)
    camera: Camera = field(default_factory=Camera)
    # 这只狗上关掉的技能：capability_id → 原因（给用户听的话）。关掉的照样列在能力里，available 为假、带这个原因，
    # 慢脑能照实说"为什么做不了"。用在：这只狗的 go2 版本不让做的（比心），这只狗的硬件不适合做的（背着相机翻跟头）。
    skills_off: dict[str, str] = field(default_factory=dict)
    arm_default_s: float = 600.0            # 操作员布防一次管多久（./run.sh ctl arm 不写 --minutes 时）

    @property
    def latch_file(self) -> Path:
        return Path(self.state_dir) / "latch.json"

    @property
    def places_file(self) -> Path:
        return Path(self.navigation.places_file or Path(self.state_dir) / "places.json")


ARM_MAX_S = 1800.0   # 布防一次最长：到点自己撤，忘了撤也不会一直开着


def _number(raw: dict[str, Any], key: str, low: float, high: float) -> None:
    value = raw.get(key)
    if value is None:
        return
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{key} 要是数")
    if not low <= value <= high:
        raise ValueError(f"{key}={value} 不在 {low}～{high}")


def parse(raw: Any) -> Config:
    if not isinstance(raw, dict):
        raise ValueError("配置要是一个 JSON 对象")
    known = {f.name for f in fields(Config)}
    unknown = sorted(set(raw) - known)
    if unknown:
        raise ValueError(f"不认识的配置项：{', '.join(unknown)}")
    if not isinstance(raw.get("socket"), str) or not raw["socket"]:
        raise ValueError("要写 body/1 的 socket")
    for key in ("robot_id", "state_dir", "operator_socket"):
        if key in raw and (not isinstance(raw[key], str) or not raw[key]):
            raise ValueError(f"{key} 要是非空字符串")
    if "socket_group" in raw and (not isinstance(raw["socket_group"], str) or not raw["socket_group"].strip()):
        raise ValueError("socket_group 要是非空组名")
    if Path(raw["socket"]).resolve() == Path(raw.get("operator_socket", Config.operator_socket)).resolve():
        raise ValueError("socket 和 operator_socket 必须分开")
    if raw.get("go2_robot") is not None and (not isinstance(raw["go2_robot"], str) or not raw["go2_robot"]):
        raise ValueError("go2_robot 要是非空字符串")
    domain = raw.get("ros_domain_id")
    if domain is not None and (type(domain) is not int or not 0 <= domain <= 232):
        raise ValueError("ros_domain_id 要是 0～232 的整数")
    uids = raw.get("operator_uids", [0])
    if not isinstance(uids, list) or not uids or not all(type(u) is int and u >= 0 for u in uids):
        raise ValueError("operator_uids 要是非空的用户 id 列表")
    _number(raw, "lease_ttl_s", 0.5, 10)
    _number(raw, "go2_status_max_age_s", MIN_STATUS_MAX_AGE_S, MAX_STATUS_MAX_AGE_S)
    _number(raw, "set_mode_timeout_s", 0.2, 5)
    _number(raw, "arm_default_s", 10, ARM_MAX_S)
    off = raw.get("skills_off", {})
    if not isinstance(off, dict) or not all(isinstance(v, str) and v.strip() for v in off.values()):
        raise ValueError("skills_off 要是 技能 → 原因（非空的字）的表")
    unknown_skills = sorted(set(off) - set(SKILL_IDS))
    if unknown_skills:
        raise ValueError(f"skills_off 里有不认识的技能：{', '.join(unknown_skills)}（有 {' / '.join(SKILL_IDS)}）")
    limits = raw.get("limits", {})
    topics = raw.get("topics", {})
    if not isinstance(limits, dict) or not isinstance(topics, dict):
        raise ValueError("limits、topics 要是对象")
    try:
        limits = VelocityLimits(**limits)
        topics = Topics(**topics)
    except TypeError as e:
        raise ValueError(f"limits / topics 里有不认识的项：{e}") from None
    for name in ("linear_m_s", "lateral_m_s", "yaw_rad_s"):
        _number({name: getattr(limits, name)}, name, 0.05, 1.5)
    for entry in fields(Topics):
        value = getattr(topics, entry.name)
        if not isinstance(value, str) or not ROS_NAME.fullmatch(value):
            raise ValueError(f"topics.{entry.name} 要是 ROS 话题名")
    if topics.ai_agent_velocity.split("/")[-1] in ("cmd_vel", "cmd_vel_direct", "cmd_vel_web", "cmd_vel_rc"):
        raise ValueError("topics.ai_agent_velocity 必须走 AI 输入，不能使用导航、手动或直通速度")
    navigation = _navigation(raw.get("navigation", {}))
    if navigation.backend == "pct" and (
        navigation.topics.velocity.lstrip("/") == topics.ai_agent_velocity.lstrip("/")
    ):
        raise ValueError(
            "navigation.topics.velocity 不能是 topics.ai_agent_velocity：那是 runtime 自己发的，订阅它会自己转发自己"
        )
    follow = raw.get("follow", {})
    if not isinstance(follow, dict) or set(follow) - {f.name for f in fields(Follow)}:
        raise ValueError("follow 要是对象，只有 risk_class、max_duration_s 两项")
    if follow.get("risk_class", "normal") not in ("normal", "elevated"):
        raise ValueError("follow.risk_class 要是 normal / elevated")
    _number(follow, "max_duration_s", 10, 1800)
    camera = _camera(raw.get("camera", {}))
    rest = {k: v for k, v in raw.items()
            if k not in ("limits", "topics", "operator_uids", "navigation", "follow", "camera")}
    return Config(**rest, operator_uids=tuple(uids), limits=limits, topics=topics, navigation=navigation,
                  follow=Follow(**follow), camera=camera)


def _navigation(raw: Any) -> Navigation:
    if not isinstance(raw, dict):
        raise ValueError("navigation 要是对象")
    known = {f.name for f in fields(Navigation)}
    unknown = sorted(set(raw) - known)
    if unknown:
        raise ValueError(f"navigation 里有不认识的项：{', '.join(unknown)}")
    backend = raw.get("backend", "none")
    if backend not in NAVIGATION_BACKENDS:
        raise ValueError(f"navigation.backend 要是 {' / '.join(NAVIGATION_BACKENDS)} 之一")
    for key, low, high in (("tolerance_m", 0.1, 2.0), ("max_duration_s", 10, 1800), ("no_progress_s", 5, 600)):
        _number(raw, key, low, high)
    if raw.get("risk_class", "normal") not in ("normal", "elevated"):
        raise ValueError("navigation.risk_class 要是 normal / elevated（导航不设 high：high 要操作员布防才能做）")
    if backend == "pct" and raw.get("tolerance_m", Navigation.tolerance_m) <= PCT_ARRIVE_M:
        # 适配器停在 PCT_ARRIVE_M 内就报到点，随后按 tolerance_m 核验：容差不比它大的话，停在两者之间的先判到点、
        # 再判 off_goal 失败
        raise ValueError(f"pct 的 navigation.tolerance_m 要大于适配器的到点半径 {PCT_ARRIVE_M:g} m"
                         f"（现在是 {raw.get('tolerance_m')}；不写是 {Navigation.tolerance_m:g}）")
    face = raw.get("face_on_arrival", False)
    if isinstance(face, list) and face and all(isinstance(n, str) and n.strip() for n in face):
        raw = {**raw, "face_on_arrival": tuple(face)}
    elif not isinstance(face, bool):
        raise ValueError("navigation.face_on_arrival 要是 true / false，或者一组地名（只有这几个地名到了才转）")
    places = raw.get("places", [])
    if backend != "fake" and places:
        raise ValueError("navigation.places 只给假导航：pct 的地名表由操作员标（./run.sh ctl place add）")
    for key in ("map", "places_file"):
        if key in raw and not isinstance(raw[key], str):
            raise ValueError(f"navigation.{key} 要是字符串")
    if backend == "pct" and not str(raw.get("map", "")).strip():
        raise ValueError(
            "pct 要写 navigation.map，地名表按实际加载的地图区分"
        )
    topics = raw.get("topics", {})
    if not isinstance(topics, dict):
        raise ValueError("navigation.topics 要是对象")
    try:
        nav_topics = NavigationTopics(**topics)
    except TypeError as e:
        raise ValueError(f"navigation.topics 里有不认识的项：{e}") from None
    for key in topics:
        if not isinstance(topics[key], str) or not ROS_NAME.match(topics[key]):
            raise ValueError(f"navigation.topics.{key} 要是 ROS 话题名")
    if backend == "fake" and (not isinstance(places, list) or not places):
        raise ValueError("假导航要写 navigation.places：[{name, x, y}, ...]")
    parsed = []
    for p in places:
        if not isinstance(p, dict) or set(p) != {"name", "x", "y"}:
            raise ValueError("navigation.places 的每一项要是 {name, x, y}")
        if not isinstance(p["name"], str) or not p["name"].strip():
            raise ValueError("navigation.places 的 name 要是非空字符串")
        for key in ("x", "y"):
            if p[key] is None:
                raise ValueError(f"navigation.places 的 {key} 要是数")
            _number(p, key, -100, 100)
        parsed.append(Place(p["name"], float(p["x"]), float(p["y"])))
    if len({p.name for p in parsed}) != len(parsed):
        raise ValueError("navigation.places 的地名有重复")
    rest = {k: v for k, v in raw.items() if k not in ("places", "topics")}
    return Navigation(**{k: float(v) if isinstance(v, int) and not isinstance(v, bool) else v
                         for k, v in rest.items()}, places=tuple(parsed), topics=nav_topics)


def _camera(raw: Any) -> Camera:
    if not isinstance(raw, dict):
        raise ValueError("camera 要是对象")
    known = {f.name for f in fields(Camera)}
    unknown = sorted(set(raw) - known)
    if unknown:
        raise ValueError(f"camera 里有不认识的项：{', '.join(unknown)}")
    if raw.get("backend", "none") not in CAMERA_BACKENDS:
        raise ValueError(f"camera.backend 要是 {' / '.join(CAMERA_BACKENDS)} 之一")
    service = raw.get("service", Camera.service)
    if not isinstance(service, str) or not ROS_NAME.match(service):
        raise ValueError("camera.service 要是 ROS 服务名，例如 /go2_runtime/camera/snapshot")
    domain = raw.get("ros_domain_id")
    if domain is not None and (type(domain) is not int or not 0 <= domain <= 232):
        raise ValueError("camera.ros_domain_id 要是 0～232 的整数")
    if "frames_dir" in raw and (not isinstance(raw["frames_dir"], str) or not raw["frames_dir"]):
        raise ValueError("camera.frames_dir 要是非空字符串")
    keep = raw.get("keep", Camera.keep)
    if type(keep) is not int or not 1 <= keep <= 1000:
        raise ValueError("camera.keep 要是 1～1000 的整数（帧在 /run 里，占内存）")
    if "timeout_s" in raw and raw["timeout_s"] is None:
        raise ValueError("timeout_s 要是数")
    _number(raw, "timeout_s", 0.5, 10)
    unit = raw.get("owner_unit")
    if unit is not None and (not isinstance(unit, str) or not UNIT_NAME.match(unit)):
        raise ValueError("camera.owner_unit 要是 systemd 单元名，例如 navigation.service")
    values = {k: float(v) if k == "timeout_s" else v for k, v in raw.items()}
    if raw.get("direct") is not None:
        if raw.get("backend") != "snapshot":
            raise ValueError("camera.direct 只和 backend = \"snapshot\" 一起用：所有者在跑时从它的帧里取")
        if unit is None:
            raise ValueError("camera.direct 要写 camera.owner_unit：不知道相机归谁就不能自己开")
        values["direct"] = _direct(raw["direct"])
        timeout = values.setdefault("timeout_s", DIRECT_TIMEOUT_S)
        if timeout < DIRECT_MIN_TIMEOUT_S:
            raise ValueError(f"camera.timeout_s={timeout:g} 太短：direct 开一次相机取一张约 2 s，"
                             f"至少 {DIRECT_MIN_TIMEOUT_S:g}")
    return Camera(**values)


def _direct(raw: Any) -> Direct:
    if not isinstance(raw, dict):
        raise ValueError("camera.direct 要是对象")
    unknown = sorted(set(raw) - {f.name for f in fields(Direct)})
    if unknown:
        raise ValueError(f"camera.direct 里有不认识的项：{', '.join(unknown)}")
    for key in ("device", "lock"):
        value = raw.get(key, getattr(Direct, key, None))
        if not isinstance(value, str) or not value.startswith("/"):
            raise ValueError(f"camera.direct.{key} 要是绝对路径")
    fmt = raw.get("input_format", Direct.input_format)
    if not isinstance(fmt, str) or not re.fullmatch(r"[a-z0-9]{1,16}", fmt):
        raise ValueError("camera.direct.input_format 要是 ffmpeg 的输入格式名，例如 mjpeg")

    def ints(key: str, count: int) -> tuple[int, ...]:
        value = raw.get(key, getattr(Direct, key))
        items = list(value) if count > 1 and isinstance(value, (list, tuple)) else [value]
        if len(items) != count or not all(type(v) is int and 0 <= v <= 20000 for v in items):
            raise ValueError(f"camera.direct.{key} 要是 {count} 个 0～20000 的整数" if count > 1
                             else f"camera.direct.{key} 要是 1～20000 的整数")
        return tuple(items)

    width, height, fps = ints("width", 1)[0], ints("height", 1)[0], ints("fps", 1)[0]
    x, y, crop_w, crop_h = crop = ints("crop", 4)
    out_w, out_h = output = ints("output", 2)
    if min(width, height, fps, crop_w, crop_h, out_w, out_h) < 1:
        raise ValueError("camera.direct 的宽、高、帧率都要大于 0")
    if x + crop_w > width or y + crop_h > height:
        raise ValueError(f"camera.direct.crop 超出了画面（{width}×{height}）")
    return Direct(**{**raw, "crop": crop, "output": output})


def load(path: str | Path) -> Config:
    with open(path, encoding="utf-8") as f:
        return parse(json.load(f))
