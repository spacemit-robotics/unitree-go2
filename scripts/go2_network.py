#!/usr/bin/env python3
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
#
# SPDX-License-Identifier: Apache-2.0
"""Runtime Wi-Fi/AP setup, LAN discovery and the shared Go2 web hostname."""

from __future__ import annotations

import fcntl
import hashlib
import ipaddress
import json
from pathlib import Path
import re
import socket
import subprocess
import threading
import time
from typing import Callable
from urllib.request import Request, urlopen
from uuid import uuid4

import dbus

APPLICATION_ID = "unitree-go2-sdk"
DISCOVERY_PROTOCOL = "go2-sdk-web-1"
DISCOVERY_PORT = 38082
DISCOVERY_GROUP = "239.255.77.3"
PEER_TIMEOUT = 3.0


def valid_robot_id(robot: object) -> bool:
    return isinstance(robot, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", robot) is not None


def robot_hostname(robot: str) -> str:
    # Robot IDs can contain underscores and differ only in case. DNS labels cannot.
    label = robot.lower().replace("_", "-")[:40]
    suffix = hashlib.sha256(robot.encode()).hexdigest()[:12]
    return f"go2-{label}-{suffix}.local"


def command(*args: str) -> str:
    result = subprocess.run(args, capture_output=True, text=True, timeout=30, check=False)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip()
                           or f"{args[0]} exited with code {result.returncode}")
    return result.stdout.strip()


def require(condition, message):
    if not condition:
        raise ValueError(message)


class NetworkSwitch:
    """Only use provisioned NetworkManager profiles. No profile names come from HTTP."""

    dropin = Path("/etc/systemd/system/go2.service.d/network.conf")

    def __init__(self, robot, port):
        self.robot, self.port = robot, port
        import yaml

        try:
            settings = yaml.safe_load(Path("/etc/unitree-go2/robot.yaml").read_text())["robot"]
        except yaml.YAMLError as exc:
            raise ValueError("请检查本机 robot.yaml") from exc
        require(settings["id"] == self.robot, "设备信息不匹配")
        wifi = settings.get("wifi_connection")
        require(wifi, "请在本机 robot.yaml 指定已保存的 Wi-Fi")

        def profile(name, fields):
            lines = command(
                "nmcli", "-e", "no", "-g", fields, "con", "show", "id", name
            ).splitlines()
            require(len(lines) == len(fields.split(",")), "网络配置不完整或重名")
            return lines

        common = "connection.uuid,802-11-wireless.mode,802-11-wireless.ssid"
        w, kind, ws = profile(wifi, common)
        a, ap, ssid, self.nic, cidr, method = profile(
            "go2-sdk-ap-" + self.robot,
            common + ",connection.interface-name,ipv4.addresses,ipv4.method",
        )
        require(
            kind in ("infrastructure", "")
            and ap == "ap"
            and method == "shared"
            and self.nic
            and ssid == settings.get("ap_ssid", ssid),
            "请检查本机热点与 Wi-Fi 配置",
        )
        self.ap_address = str(ipaddress.IPv4Interface(cidr).ip)
        self.uuid = {"wifi": w, "ap": a}
        self.ssid = {"wifi": ws, "ap": ssid}
        current, self.address = self.active()
        require(current in (a, w), "当前连接与本机网络配置不一致")
        self.source = "ap" if current == a else "wifi"
        self.target = "wifi" if current == a else "ap"

    def active(self):
        rows = command(
            "nmcli", "-g", "GENERAL.CON-UUID,IP4.ADDRESS", "dev", "show", self.nic
        ).splitlines()
        require(len(rows) >= 2, "正在获取网络地址，请稍后重试")
        return rows[0], str(ipaddress.IPv4Interface(rows[1]).ip)

    def describe(self):
        return {
            "robot": self.robot,
            "mode": self.source,
            "ssid": self.ssid[self.source],
            "address": self.address,
            "target": self.target,
            "name": self.ssid[self.target],
            "host": self.ap_address if self.target == "ap" else robot_hostname(self.robot),
        }

    def activate(self, mode):
        command(
            "nmcli",
            "--wait",
            "28",
            "con",
            "up",
            "uuid",
            self.uuid[mode],
            "ifname",
            self.nic,
        )
        current, address = self.active()
        require(current == self.uuid[mode], "网络未就绪")
        if mode == "ap":
            require(address == self.ap_address, "热点地址异常")
            command(
                "ip",
                "-4",
                "route",
                "replace",
                "224.0.0.251/32",
                "dev",
                self.nic,
                "src",
                address,
            )
        # NetworkManager removes routes tied to the old address on deactivation.
        with urlopen(f"http://{address}:{self.port}/api/status", timeout=3) as r:
            require(json.load(r)["robot"] == self.robot, "切换后本机网页不可用")

    def apply(self):
        require(self.active()[0] == self.uuid[self.source], "网络已变化，请重新确认")
        path = self.dropin
        path.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
        previous = path.read_bytes() if path.exists() else None
        tmp = path.with_suffix(".tmp")
        changed = False
        try:
            self.activate(self.target)
            tmp.write_text(f"[Service]\nEnvironment=GO2_NETWORK_MODE={self.target}\n")
            tmp.chmod(0o644)
            tmp.replace(path)
            changed = True
            command("systemctl", "daemon-reload")
        except Exception:
            try:
                if changed:
                    if previous is None:
                        path.unlink()
                    else:
                        tmp.write_bytes(previous)
                        tmp.chmod(0o644)
                        tmp.replace(path)
                    command("systemctl", "daemon-reload")
            finally:
                self.activate(self.source)
            raise


def check_network_idle(state):
    require(
        state.get("control_source") == "web" and state.get("settled") is True
        and state["connected"] and not state["person_follow_enabled"] and not state["person_follow_preview"]
        and not state["person_follow_navigation_busy"] and not state["calibration_active"]
        and not state["ai_agent_enabled"] and not state["navigation_enabled"]
        and all(abs(v) < 0.001 for v in state["velocity"] + state["axes"]),
        "请切回网页控制，退出 AI、导航、跟随和标定，保持休眠、站稳或蹲稳",
    )
    # The optional site manager reports pending jobs before it checks our switch lock.
    request = Request("http://127.0.0.1:8084/status", headers={"Origin": "http://127.0.0.1:8082"})
    try:
        with urlopen(request, timeout=2) as response:
            site = json.load(response)
    except OSError as exc:
        if isinstance(getattr(exc, "reason", exc), ConnectionRefusedError):
            return
        raise ValueError("无法确认本机服务状态") from exc
    require(site["mode"] == "off" and not site["busy"] and not site["armed"], "请先停止本机服务")


class RobotNetwork:
    def __init__(
        self, robot: str, mode: str, port: int, ap_address: str,
        wifi_connection: str, ap_password: str, ready: Callable[[], bool], logger,
        ap_band: str = "a", ap_channel: int = 0, robot_name: str = "", ap_ssid: str = "",
    ) -> None:
        if not valid_robot_id(robot) or mode not in ("wifi", "ap"):
            raise ValueError("invalid robot or network_mode")
        if not 8 <= len(ap_password) <= 63:
            raise ValueError("ap_password must contain 8 to 63 characters")
        if ap_band not in ("a", "bg") or not 0 <= ap_channel <= 196:
            raise ValueError("invalid AP band or channel")
        ap_channel = ap_channel or (149 if ap_band == "a" else 6)
        if (ap_band == "bg" and ap_channel > 14) or (ap_band == "a" and ap_channel < 32):
            raise ValueError("AP channel does not match band")
        self.robot, self.mode, self.port = robot, mode, port
        self.name = robot_name or robot
        ap_ssid = ap_ssid or f"Go2-{robot}"[:32]
        if not 1 <= len(ap_ssid.encode("utf-8")) <= 32:
            raise ValueError("ap_ssid must contain 1 to 32 bytes")
        self.ap_address = ipaddress.IPv4Interface(ap_address)
        self.hostname = "go2-sdk.local"
        self.ready, self.logger = ready, logger
        self.switch_lock = threading.Lock()
        self.switch_note = ""
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._peers: dict[str, dict] = {}
        self._group = None
        self._device_group = None
        self._started_at = time.monotonic()
        self._last_claim = 0.0
        self._thread = None
        self._socket = None
        self._bus = None
        self._wifi_device = None
        self._wifi_connected = True
        self._wifi_refresh_at = 0.0
        self._restore_connection = ""
        self._ap_mdns_route: tuple[str, ...] = ()
        self._guard = open("/run/go2-web-network.lock", "a", encoding="utf-8")
        try:
            fcntl.flock(self._guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            devices = command("nmcli", "-t", "-f", "DEVICE,TYPE", "device").splitlines()
            self.interface = next(line.rsplit(":", 1)[0] for line in devices if line.endswith(":wifi"))
            self._bus = dbus.SystemBus(private=True)
            self._server = dbus.Interface(
                self._bus.get_object("org.freedesktop.Avahi", "/"), "org.freedesktop.Avahi.Server"
            )
            active = command("nmcli", "-g", "GENERAL.CON-UUID", "device", "show", self.interface)
            manager = dbus.Interface(
                self._bus.get_object("org.freedesktop.NetworkManager", "/org/freedesktop/NetworkManager"),
                "org.freedesktop.NetworkManager",
            )
            self._wifi_device = dbus.Interface(
                self._bus.get_object("org.freedesktop.NetworkManager",
                                     manager.GetDeviceByIpIface(self.interface)),
                "org.freedesktop.DBus.Properties",
            )
            self._ap_ssid = ap_ssid
            if mode == "wifi":
                current = command("nmcli", "-g", "GENERAL.CONNECTION", "device", "show", self.interface)
                try:
                    if wifi_connection:
                        command("nmcli", "connection", "modify", wifi_connection, "802-11-wireless.powersave", "2")
                    if wifi_connection and current != wifi_connection:
                        command("nmcli", "--wait", "20", "connection", "up", wifi_connection,
                                "ifname", self.interface)
                except (RuntimeError, subprocess.SubprocessError) as exc:
                    self.logger.warning(f"Preferred Wi-Fi {wifi_connection} unavailable: {exc}")
                    active = command("nmcli", "-g", "GENERAL.CON-UUID", "device", "show", self.interface)
                    if not active or active == "--":
                        self._connect_fallback(wifi_connection)
                active = command("nmcli", "-g", "GENERAL.CON-UUID", "device", "show", self.interface)
                if not active or active == "--":
                    self._connect_fallback(wifi_connection)
                    active = command("nmcli", "-g", "GENERAL.CON-UUID", "device", "show", self.interface)
                self.ssid = command("nmcli", "-g", "802-11-wireless.ssid", "connection", "show", active)
            else:
                self.ssid = ap_ssid
                profile = f"go2-sdk-ap-{robot}"
                self._restore_connection = active if active and active != "--" else ""
                profiles = command("nmcli", "-g", "NAME", "connection", "show").splitlines()
                if profile in profiles:
                    profile_uuid = command("nmcli", "-g", "connection.uuid", "connection", "show", profile)
                    if self._restore_connection == profile_uuid:
                        self._restore_connection = command(
                            "nmcli", "-g", "connection.uuid", "connection", "show", wifi_connection
                        ) if wifi_connection else ""
                if profile not in profiles:
                    # Bianbu's nmcli 1.54.3 can crash while adding Wi-Fi profiles.
                    # Use NetworkManager's settings API for creation instead.
                    settings = dbus.Interface(
                        self._bus.get_object("org.freedesktop.NetworkManager",
                                             "/org/freedesktop/NetworkManager/Settings"),
                        "org.freedesktop.NetworkManager.Settings",
                    )
                    settings.AddConnection(dbus.Dictionary({
                        "connection": {"id": profile, "uuid": str(uuid4()),
                                       "type": "802-11-wireless", "interface-name": self.interface,
                                       "autoconnect": False},
                        "802-11-wireless": {"ssid": dbus.ByteArray(self.ssid.encode("utf-8")), "mode": "ap"},
                        "ipv4": {"method": "shared"}, "ipv6": {"method": "disabled"},
                    }, signature="sa{sv}"))
                command("nmcli", "connection", "modify", profile,
                        "802-11-wireless.ssid", self.ssid,
                        "802-11-wireless.mode", "ap", "802-11-wireless.band", ap_band,
                        "802-11-wireless.channel", str(ap_channel), "802-11-wireless.powersave", "2",
                        "802-11-wireless-security.key-mgmt", "wpa-psk",
                        "802-11-wireless-security.proto", "rsn",
                        "802-11-wireless-security.pairwise", "ccmp",
                        "802-11-wireless-security.group", "ccmp",
                        "802-11-wireless-security.psk", ap_password,
                        "ipv4.method", "shared", "ipv4.addresses", str(self.ap_address),
                        "ipv6.method", "disabled", "connection.autoconnect", "no")
                command("nmcli", "connection", "up", profile, "ifname", self.interface)
            primary = self._wait_for_address()
            self.address = primary["local"]
            self.subnet = ipaddress.IPv4Interface(f"{self.address}/{primary['prefixlen']}").network
            if mode == "ap":
                # aioice joins mDNS on the interface selected by the IPv4 route.
                # NetworkManager shared profiles do not retain multicast routes.
                route = ("224.0.0.251/32", "dev", self.interface, "src", self.address)
                command("ip", "-4", "route", "replace", *route)
                self._ap_mdns_route = route
            self._socket = self._discovery_socket(mode, self.address)
            self.logger.info(f"Go2 {mode}: {self.ssid}; shared URL http://{self.hostname}:{port}")
        except BaseException:
            self.close()
            raise

    def _discovery_socket(self, mode: str, address: str) -> socket.socket:
        # Membership belongs to the socket and interface, not the DHCP address.
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, self.interface.encode() + b"\0")
            if mode == "wifi":
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(address))
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
                sock.setsockopt(
                    socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                    socket.inet_aton(DISCOVERY_GROUP) + socket.inet_aton(address),
                )
            sock.bind(("0.0.0.0", DISCOVERY_PORT))
            sock.settimeout(0.05)
            return sock
        except BaseException:
            sock.close()
            raise

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="go2-network", daemon=True)
        self._thread.start()

    def _connect_fallback(self, preferred: str) -> None:
        settings = dbus.Interface(
            self._bus.get_object("org.freedesktop.NetworkManager", "/org/freedesktop/NetworkManager/Settings"),
            "org.freedesktop.NetworkManager.Settings",
        )
        candidates = []
        for path in settings.ListConnections():
            profile = dbus.Interface(self._bus.get_object("org.freedesktop.NetworkManager", path),
                                     "org.freedesktop.NetworkManager.Settings.Connection").GetSettings()
            connection = profile["connection"]
            wireless = profile.get("802-11-wireless", {})
            if (connection["type"] != "802-11-wireless"
                    or wireless.get("mode", "infrastructure") != "infrastructure"
                    or not connection.get("autoconnect", True)
                    or preferred in (connection["id"], connection["uuid"])):
                continue
            candidates.append((int(connection.get("autoconnect-priority", 0)), str(connection["uuid"])))
        for _, uuid in sorted(candidates, reverse=True):
            try:
                command("nmcli", "--wait", "20", "connection", "up", "uuid", uuid, "ifname", self.interface)
                return
            except RuntimeError as exc:
                self.logger.warning(f"Fallback Wi-Fi {uuid} unavailable: {exc}")
        raise RuntimeError("No saved automatic Wi-Fi network is available")

    @staticmethod
    def _free(group) -> None:
        if group is not None:
            try:
                group.Free()
            except dbus.DBusException:
                pass

    def _release(self) -> None:
        self._free(self._group)
        self._free(self._device_group)
        self._group = self._device_group = None

    def _publish(self, hostname, group):
        if group is not None:
            if group.GetState() not in (3, 4):
                return group
            self._free(group)
        group = dbus.Interface(
            self._bus.get_object("org.freedesktop.Avahi", self._server.EntryGroupNew()),
            "org.freedesktop.Avahi.EntryGroup",
        )
        try:
            # Scope the IPv4 record to Wi-Fi and answer on both mDNS transports.
            group.AddRecord(
                socket.if_nametoindex(self.interface), -1, dbus.UInt32(1), hostname,
                dbus.UInt16(1), dbus.UInt16(1), dbus.UInt32(120),
                dbus.ByteArray(socket.inet_aton(self.address)),
            )
            group.Commit()
        except dbus.DBusException:
            self._free(group)
            raise
        self.logger.info(f"Published {hostname} for {self.robot}")
        return group

    def _elect(self) -> None:
        with self._lock:
            leader = min([self.robot, *self._peers])
        now = time.monotonic()
        if leader != self.robot and self._group is not None:
            self._free(self._group)
            self._group = None
        if now - self._last_claim <= 1.0:
            return
        self._last_claim = now
        if self.mode == "wifi":
            self._device_group = self._publish(robot_hostname(self.robot), self._device_group)
        if leader == self.robot and now - self._started_at > 2.0:
            self._group = self._publish(self.hostname, self._group)

    def _receive(self, payload: bytes, source: str) -> None:
        try:
            data = json.loads(payload)
            robot = data["robot"]
            port = data["port"]
            if (
                data.get("protocol") != DISCOVERY_PROTOCOL or not valid_robot_id(robot) or robot == self.robot
                or data.get("network_mode") != "wifi" or self.mode != "wifi"
                or data.get("hostname") != self.hostname
                or ipaddress.IPv4Address(source) not in self.subnet
                or isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535
                or not isinstance(data.get("connected"), bool)
            ):
                return
            with self._lock:
                self._peers[robot] = {
                    "address": source, "port": port, "connected": data["connected"],
                    "name": data.get("name") if isinstance(data.get("name"), str) else robot,
                    "network_mode": "wifi", "ssid": data.get("ssid", ""), "seen": time.monotonic(),
                }
        except (ValueError, KeyError, TypeError):
            return

    def switch_info(self):
        return {**NetworkSwitch(self.robot, self.port).describe(), "message": self.switch_note}

    def switch(self, data, status):
        require(isinstance(data, dict) and data.get("confirmed") is True and data.get("robot") == self.robot,
                "请在本机确认切换")
        require(self.switch_lock.acquire(False), "正在切换网络")
        try:
            network = NetworkSwitch(self.robot, self.port)
            require(data.get("target") == network.target and data.get("name") == network.ssid[network.target],
                    "网络已变化，请重新确认")
            check_network_idle(status())

            def run():
                try:
                    time.sleep(0.8)  # Deliver the acknowledgement before changing interfaces.
                    check_network_idle(status())
                    network.apply()
                    self.switch_note = ""
                except (OSError, ValueError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as exc:
                    self.switch_note = "切换失败，请核对当前网络"
                    self.logger.warning(f"Network switch failed: {exc}")
                finally:
                    self.switch_lock.release()

            self.switch_note = "切换中"
            threading.Thread(target=run, daemon=True).start()
        except Exception:
            self.switch_lock.release()
            raise

    def _wait_for_address(self) -> dict:
        # NetworkManager may report an active profile before DHCP assigns IPv4.
        deadline = time.monotonic() + 10
        while True:
            devices = json.loads(command("ip", "-j", "-4", "address", "show", "dev", self.interface))
            for device in devices:
                for address in device.get("addr_info", []):
                    if address.get("scope") == "global":
                        return address
            if time.monotonic() >= deadline:
                raise RuntimeError(f"No IPv4 address on {self.interface}")
            time.sleep(0.25)

    def _refresh_wifi(self) -> None:
        config = self._wifi_device.Get("org.freedesktop.NetworkManager.Device", "Ip4Config")
        access_point = self._wifi_device.Get("org.freedesktop.NetworkManager.Device.Wireless", "ActiveAccessPoint")
        # NetworkManager mode 3 is an access point, with no upstream AP object.
        hotspot = self._wifi_device.Get("org.freedesktop.NetworkManager.Device.Wireless", "Mode") == 3
        if config == "/" or (not hotspot and access_point == "/"):
            self._wifi_connected = False
            self._release()
            with self._lock:
                self._peers.clear()
            return
        properties = dbus.Interface(self._bus.get_object("org.freedesktop.NetworkManager", config),
                                    "org.freedesktop.DBus.Properties")
        addresses = properties.Get("org.freedesktop.NetworkManager.IP4Config", "AddressData")
        if not addresses:
            self._wifi_connected = False
            self._release()
            return
        primary = addresses[0]
        address = str(primary["address"])
        subnet = ipaddress.IPv4Interface(f"{address}/{int(primary['prefix'])}").network
        mode = "ap" if hotspot else "wifi"
        if hotspot:
            ssid = self._ap_ssid
        else:
            properties = dbus.Interface(self._bus.get_object("org.freedesktop.NetworkManager", access_point),
                                        "org.freedesktop.DBus.Properties")
            ssid = bytes(properties.Get("org.freedesktop.NetworkManager.AccessPoint", "Ssid")).decode(
                "utf-8", errors="replace"
            )
        if mode != self.mode or address != self.address or subnet != self.subnet or not self._wifi_connected:
            self._wifi_connected = False
            self._release()
            with self._lock:
                self._peers.clear()
            replacement = self._discovery_socket(mode, address)
            self._socket.close()
            self._socket = replacement
            if self.mode == "ap" and mode == "wifi":
                self._restore_connection = ""
                self._ap_mdns_route = ()
            self.mode, self.address, self.subnet = mode, address, subnet
            self.logger.info(f"Go2 {mode}: {ssid}; address {address}")
        self.ssid = ssid
        self._wifi_connected = True

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                now = time.monotonic()
                if now >= self._wifi_refresh_at:
                    self._wifi_refresh_at = now + 2.0
                    self._refresh_wifi()
                if not self._wifi_connected:
                    self._stop.wait(0.5)
                    continue
                with self._lock:
                    self._peers = {key: peer for key, peer in self._peers.items()
                                   if now - peer["seen"] < PEER_TIMEOUT}
                if self.mode == "wifi":
                    message = json.dumps({
                        "protocol": DISCOVERY_PROTOCOL, "robot": self.robot,
                        "name": self.name, "port": self.port,
                        "network_mode": self.mode, "hostname": self.hostname,
                        "connected": bool(self.ready()), "ssid": self.ssid,
                    }).encode()
                    self._socket.sendto(message, (str(self.subnet.broadcast_address), DISCOVERY_PORT))
                    self._socket.sendto(message, (DISCOVERY_GROUP, DISCOVERY_PORT))
                    until = time.monotonic() + 0.35
                    while time.monotonic() < until and not self._stop.is_set():
                        try:
                            payload, source = self._socket.recvfrom(2048)
                        except socket.timeout:
                            continue
                        self._receive(payload, source[0])
                self._elect()
            except (OSError, RuntimeError, subprocess.SubprocessError, dbus.DBusException) as exc:
                if isinstance(exc, dbus.DBusException):
                    self._release()
                self.logger.warning(f"Go2 network: {exc}")
            self._stop.wait(0.15 if self.mode == "wifi" else 0.5)

    def devices(self) -> list[dict]:
        with self._lock:
            peers = dict(self._peers)
        result = []
        for robot in sorted({self.robot, *peers}):
            peer = peers.get(robot)
            online = bool(peer and time.monotonic() - peer["seen"] < PEER_TIMEOUT and peer["connected"])
            local = robot == self.robot
            result.append({
                "robot": robot, "name": self.name if local else peer.get("name", robot),
                "connected": bool(self.ready()) if local else online,
                "network_mode": self.mode if local else (peer or {}).get("network_mode"),
                "ssid": self.ssid if local else (peer or {}).get("ssid", ""),
            })
        return result

    def endpoint(self, robot: str) -> tuple[str, int] | None:
        with self._lock:
            peer = self._peers.get(robot)
            if peer and peer["connected"] and time.monotonic() - peer["seen"] < PEER_TIMEOUT:
                return peer["address"], peer["port"]
        return None

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=7)
        self._release()
        if self._socket is not None:
            self._socket.close()
        if self._bus is not None:
            self._bus.close()
        if self._ap_mdns_route:
            try:
                command("ip", "-4", "route", "del", *self._ap_mdns_route)
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self.logger.warning(f"Cannot remove AP mDNS route: {exc}")
            self._ap_mdns_route = ()
        if self._restore_connection:
            try:
                command("nmcli", "connection", "up", "uuid", self._restore_connection)
            except (RuntimeError, subprocess.SubprocessError) as exc:
                self.logger.error(f"Cannot restore Wi-Fi: {exc}")
        self._guard.close()
