"""S-1：到 go2 的运动命令只从 safety/output.py 出去。别的模块不调 set_mode / send_velocity。

例外：go2/ 是 link 的实现本身；testport.py 的 TestLink 包着假 go2，control.set 扮演拿遥控的操作员。
"""

import ast
import unittest
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src" / "go2_runtime"
COMMANDS = {"set_mode", "send_velocity"}
DRIVING_TOPICS = ("/cmd_vel", "/go2/set_mode")   # /cmd_vel 也查出 /cmd_vel_ai、/cmd_vel_direct
ALLOWED = {Path("safety/output.py"), Path("testport.py")}


def _goal_publisher(call: ast.Call) -> bool:
    """create_publisher 的第一个参数是 PoseStamped（目标），不是速度。"""
    if not call.args:
        return False
    kind = call.args[0]
    name = kind.attr if isinstance(kind, ast.Attribute) else kind.id if isinstance(kind, ast.Name) else ""
    return name.lstrip("_") == "PoseStamped"


def _hits(tree) -> list:
    """下面那条规则在一段代码里查出来的（给"查得出来"那条用）。"""
    return [n for n in ast.walk(tree)
            if (isinstance(n, ast.ImportFrom) and n.level >= 2)
            or (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                and (n.func.attr in COMMANDS | {"create_client", "call_async"}
                     or (n.func.attr == "create_publisher" and not _goal_publisher(n))))
            or (isinstance(n, ast.Constant) and isinstance(n.value, str) and any(t in n.value for t in DRIVING_TOPICS))]


class OnlyExitTest(unittest.TestCase):
    def test_motion_commands_leave_through_output_only(self):
        offenders = []
        for path in SRC.rglob("*.py"):
            rel = path.relative_to(SRC)
            if rel in ALLOWED or rel.parts[0] == "go2":
                continue
            for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
                if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in COMMANDS:
                    offenders.append(f"{rel}:{node.lineno} {node.func.attr}")
        self.assertEqual(offenders, [])

    def test_navigation_backends_cannot_reach_the_dog(self):
        """导航后端不直接驱动狗（navigation/backend.py）：不拿 go2 的 link、不碰 safety 的出口和闸门，不自己发
        /cmd_vel、调 /go2/set_mode，不建客户端；速度只经 step() 或 runtime 给的 sink（逐条直通，
        里面是闸门）交回。发布者只许发目标（PoseStamped）：pct 后端要给
        对方的路线节点发目标和原地目标（navigation/pct.py）。适配器订阅对方控制器的速度（话题名在 config.py），
        不往那里发。动态拼出来的话题名、换了名字的消息类型查不到，评审接新适配器时还要人看一遍。"""
        offenders = []
        for path in (SRC / "navigation").rglob("*.py"):
            rel = path.relative_to(SRC)
            tree = ast.parse(path.read_text(encoding="utf-8"))
            docs = {id(n.body[0].value) for n in ast.walk(tree)
                    if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and n.body
                    and isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant)}
            for node in ast.walk(tree):
                if id(node) in docs:
                    continue   # 说明里可以提这些话题
                if isinstance(node, ast.ImportFrom):
                    module = node.module or ""
                    if node.level >= 2 or (node.level == 0 and module.split(".")[0] == "go2_runtime"):
                        offenders.append(f"{rel}:{node.lineno} from {'.' * node.level}{module} import")
                elif isinstance(node, ast.Import):
                    offenders += [f"{rel}:{node.lineno} import {a.name}" for a in node.names
                                  if a.name.split(".")[0] == "go2_runtime"]
                elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and (
                        node.func.attr in COMMANDS | {"create_client", "call_async"}
                        or (node.func.attr == "create_publisher" and not _goal_publisher(node))):
                    offenders.append(f"{rel}:{node.lineno} {node.func.attr}")
                elif isinstance(node, ast.Constant) and isinstance(node.value, str) and any(
                        topic in node.value for topic in DRIVING_TOPICS):
                    offenders.append(f"{rel}:{node.lineno} {node.value!r}")
        self.assertEqual(offenders, [])

    def test_the_navigation_check_catches_a_direct_driver(self):
        """上面那条查得出来的写法（审查给的例子）。"""
        samples = ('import rclpy\nnode.create_publisher(Twist, "/cmd_vel", 10)\n',
                   "node.create_publisher(self._Twist, topics.velocity, 10)\n",
                   "from .. import go2\n", "from ..safety.output import Output\n",
                   'client = node.create_client(SetMode, "/go2/set_mode")\n')
        for code in samples:
            self.assertTrue(_hits(ast.parse(code)), code)
        self.assertFalse(_hits(ast.parse("node.create_publisher(PoseStamped, topics.goal, qos)\n")))

    def test_camera_cannot_reach_the_dog(self):
        """取图和运动安全无关（camera/backend.py）：camera/ 不拿 go2 的 link、不碰 safety 和 body，不建发布者、
        不发运动命令。snapshot.py 用 go2/ros.py 的两个 ROS 小工具（spin_quietly、use_udp_transport），只放过这个。"""
        offenders = []
        for path in (SRC / "camera").rglob("*.py"):
            rel = path.relative_to(SRC)
            for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
                if isinstance(node, ast.ImportFrom) and node.level >= 2:
                    names = {a.name for a in node.names}
                    if not (node.module == "go2.ros" and names <= {"spin_quietly", "use_udp_transport"}):
                        offenders.append(f"{rel}:{node.lineno} from {'.' * node.level}{node.module} import")
                elif isinstance(node, (ast.Import, ast.ImportFrom)):
                    module = node.module if isinstance(node, ast.ImportFrom) else node.names[0].name
                    if (module or "").split(".")[0] == "go2_runtime":
                        offenders.append(f"{rel}:{node.lineno} import {module}")
                elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in (
                        COMMANDS | {"create_publisher"}):
                    offenders.append(f"{rel}:{node.lineno} {node.func.attr}")
                elif isinstance(node, ast.Constant) and isinstance(node.value, str) and any(
                        topic in node.value for topic in DRIVING_TOPICS):
                    offenders.append(f"{rel}:{node.lineno} {node.value!r}")
        self.assertEqual(offenders, [])

    def test_no_robot_brain_imports(self):
        """runtime 只对着 contracts 实现，不引用 robot_brain（omni-agent ADR-0001）。"""
        for path in SRC.rglob("*.py"):
            for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
                names = ([a.name for a in node.names] if isinstance(node, ast.Import)
                         else [node.module or ""] if isinstance(node, ast.ImportFrom) else [])
                self.assertFalse([n for n in names if n.split(".")[0] in ("robot_brain", "omni_agent")],
                                 f"{path.relative_to(SRC)} 引用了大脑或启动器")


if __name__ == "__main__":
    unittest.main()
