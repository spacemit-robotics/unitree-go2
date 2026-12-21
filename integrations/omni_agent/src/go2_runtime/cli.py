"""操作员命令 ./run.sh ctl：解除停止锁存（S-6）、看状态。经 runtime 的操作员入口，只认 root（sudo）。

    sudo ./run.sh ctl unlock                  # 检查身体、没在动才解除；先落盘、再生效
    ./run.sh ctl status
    sudo ./run.sh ctl place add 门口          # 标地名（pct 导航）：定位上了、狗停稳了，记下这里的 map 坐标
    sudo ./run.sh ctl place rm 门口 / place list
"""

from __future__ import annotations

import argparse
import json
import socket
import sys

DEFAULT_SOCKET = "/run/unitree-go2-agent/operator.sock"


def ask(path: str, cmd: str, **fields) -> dict:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(10)
        s.connect(path)
        s.sendall(json.dumps({"cmd": cmd, **fields}, ensure_ascii=False).encode() + b"\n")
        return json.loads(s.makefile(encoding="utf-8").readline())


def format_places(state: dict) -> str:
    """依次显示定位、最近一次路线回执和已标地点。"""
    loc, here = state.get("localization") or {}, state.get("here")
    if loc.get("localized"):
        head = f"已定位（{loc.get('state')}，{loc.get('age_s')} s 前）"
    elif loc.get("state") is None:
        head = "未收到定位状态，请检查 saved_map 导航和 ROS 域"
    else:
        head = f"定位不可用（{loc.get('state')}，{loc.get('age_s')} s 前），请等待重新定位后再标定"
    lines = [head]
    problem = state.get("pose_problem")
    if problem:
        lines.append(f"位姿不可信：{problem}")
    if here is not None:
        lines.append(f"现在在：map ({here['x']:.2f}, {here['y']:.2f})，朝向 {here['yaw_deg']:.0f}°"
                     + ("" if loc.get("localized") and not problem else "（不可信）"))
    route = state.get("route")
    if route is None:
        lines.append("未收到全局路线状态，请检查 PCT 规划器")
    else:
        kind = "原地目标" if route.get("hold") else "路线"
        lines.append(f"最近{kind}回执 {route['state']}，request_id={route['request_id']}")
    lines.append(f"配置地图 {state.get('map')}，地名表 {state.get('file')}")
    if state.get("problem"):
        lines.append(f"地名表用不了：{state['problem']}")
    for p in state.get("places", []):
        far = "" if p.get("distance_m") is None else f"  离这里 {p['distance_m']:.2f} m"
        lines.append(f"  {p['name']}：({p['x']:.2f}, {p['y']:.2f})，朝向 {p['yaw_deg']:.0f}°{far}")
    if not state.get("places") and not state.get("problem"):
        lines.append("  （还没有地名）")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="./run.sh ctl", description="Go2 runtime 的操作员命令")
    sub = ap.add_subparsers(dest="command", required=True)
    for name, help_ in (("unlock", "解除停止锁存"), ("status", "看 runtime 的状态"),
                        ("arm", "布防：直立、倒立、空翻这些高风险动作限时可用（做之前狗还会问一遍）"),
                        ("disarm", "撤防")):
        p = sub.add_parser(name, help=help_)
        p.add_argument("--socket", default=DEFAULT_SOCKET, help=f"操作员入口（默认 {DEFAULT_SOCKET}）")
        if name == "arm":
            p.add_argument("--minutes", type=float, default=None, help="管多久（默认按配置 arm_default_s，10 分钟）")
    p = sub.add_parser("place", help="地名表（pct 导航）：add / rm / list")
    p.add_argument("action", choices=("add", "rm", "list"))
    p.add_argument("name", nargs="?", default="")
    p.add_argument("--socket", default=DEFAULT_SOCKET, help=f"操作员入口（默认 {DEFAULT_SOCKET}）")
    args = ap.parse_args(argv)
    if args.command == "place" and args.action != "list" and not args.name:
        print(f"place {args.action} 要写地名", file=sys.stderr)
        return 1
    try:
        if args.command == "place":
            answer = ask(args.socket, f"place.{args.action}", **({"name": args.name} if args.name else {}))
        elif args.command == "arm":
            answer = ask(args.socket, "arm", **({} if args.minutes is None else {"seconds": args.minutes * 60}))
        else:
            answer = ask(args.socket, args.command)
    except OSError as e:
        print(f"连不上 {args.socket}：{e}（runtime 在跑吗？要 sudo 吗？）", file=sys.stderr)
        return 1
    if args.command == "place" and args.action == "list" and answer.get("ok"):
        print(format_places(answer["state"]))
    elif args.command == "status":
        print(json.dumps(answer.get("state", answer), ensure_ascii=False, indent=2))
    else:
        print(answer.get("message", ""))
    return 0 if answer.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
