# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

"""Manage K3 Go2 device affinity for the lifetime of an opt-in systemd service."""

import argparse
import json
import os
import sys
import time
from pathlib import Path

import yaml

PROC = Path("/proc")
SYS = Path("/sys")
STATE = Path("/run/go2-affinity/previous.json")
RX_CPU = SYS / "class/tty/ttyS7/rx_cpu"


def vq_worker():
    workers = []
    for task in PROC.glob("[0-9]*"):
        try:
            if (task / "comm").read_text().strip() == "vq0" and any(
                line.split() == ["Kthread:", "1"] for line in (task / "status").read_text().splitlines()
            ):
                workers.append(int(task.name))
        except (FileNotFoundError, ProcessLookupError):
            continue
    if len(workers) != 1:
        raise ValueError(f"expected one vq0 kernel thread, found {workers}")
    return workers[0]


def mailbox_action():
    # K3 mboxes contains pairs of controller phandles and channel numbers.
    for endpoint in (SYS / "class/rpmsg").glob("rpmsg[0-9]*"):
        name = endpoint / "name"
        if not name.is_file() or not name.read_text().strip().startswith("go2-motor-"):
            continue
        for parent in endpoint.resolve().parents:
            prop = parent / "of_node/mboxes"
            if not prop.is_file():
                continue
            data = prop.read_bytes()
            handles = {data[i:i + 4] for i in range(0, len(data), 8)}
            actions = []
            for device in (SYS / "firmware/devicetree/base/soc").glob("mailbox*@*"):
                handle = device / "phandle"
                if handle.is_file() and handle.read_bytes() in handles:
                    name, address = device.name.split("@", 1)
                    actions.append(f"{address}.{name}")
            if len(actions) == 1:
                return actions[0]
            raise ValueError(f"ambiguous Go2 mailbox: {actions}")
    raise ValueError("missing Go2 RPMsg endpoint")


def irq_map():
    result = {}
    for line in (PROC / "interrupts").read_text().splitlines():
        irq, _, info = line.partition(":")
        if irq.strip().isdigit() and info.split():
            result[irq.strip()] = info.split()[-1]
    return result


def targets(small, sbus):
    labels = {"d4040800.spi"}
    if sbus:
        labels.add("ttyS7")
    labels.update({mailbox_action()} if small else {"ttyS3", "ttyS5", "ttyS6", "ttyS8"})
    for hub in (SYS / "bus/usb/devices").glob("usb*"):
        if "c0a00000.usb2" in hub.resolve().parts and (hub / "speed").read_text().strip() == "480":
            labels.add(f"xhci-hcd:{hub.name}")
    irqs = {irq: name for irq, name in irq_map().items() if name in labels}
    if set(irqs.values()) != labels or len(irqs) != len(labels):
        raise ValueError(f"missing or ambiguous IRQs for {sorted(labels)}: {irqs}")
    return irqs, vq_worker() if small else None


def restore():
    if not STATE.exists():
        return
    state = json.loads(STATE.read_text())
    cpu = state["cpu"]
    if "vq" in state:
        tid, mask, policy, priority = state["vq"]
        try:
            if vq_worker() == tid:
                if os.sched_getscheduler(tid) == os.SCHED_RR and os.sched_getparam(tid).sched_priority == 8:
                    os.sched_setscheduler(tid, policy, os.sched_param(priority))
                if os.sched_getaffinity(tid) == {int(cpu)}:
                    os.sched_setaffinity(tid, mask)
        except (OSError, ValueError) as error:
            print(f"Could not restore vq0: {error}", file=sys.stderr)
    current = irq_map()
    for irq, (name, previous) in state["irqs"].items():
        path = PROC / "irq" / irq / "smp_affinity_list"
        assigned = state.get("usb_cpus", cpu) if name.startswith("xhci-hcd:") else cpu
        if current.get(irq) == name and path.read_text().strip() == assigned and previous != assigned:
            path.write_text(previous + "\n")
    if "rx" in state and RX_CPU.exists() and RX_CPU.read_text().strip() == cpu:
        RX_CPU.write_text(state["rx"] + "\n")
    STATE.unlink()


def apply(profile):
    config = Path(os.getenv("GO2_LOCAL_CONFIG", "/etc/unitree-go2/robot.yaml"))
    if yaml.safe_load(config.read_text())["robot"].get("board_profile") != profile:
        raise ValueError(f"{profile} affinity does not match {config}")
    cpu = str(int(os.environ["GO2_CONTROL_CPU"]))
    # Native motor UARTs and the IMU do not share this accessory USB controller.
    usb_cpus = os.environ.get("GO2_USB_IRQ_CPUS", cpu) if profile == "new_bigcore" else cpu
    if usb_cpus not in (cpu, "6", "7", "6-7"):
        raise ValueError("GO2_USB_IRQ_CPUS expects 6, 7 or 6-7")
    sbus = os.environ.get("GO2_SBUS") == "true"
    # UART IRQs register only after the node opens each serial port.
    deadline = time.monotonic() + 25
    while True:
        try:
            irqs, tid = targets(profile == "new_smallcore", sbus)
            break
        except (FileNotFoundError, ValueError):
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.2)
    previous = {}
    for irq, name in irqs.items():
        path = PROC / "irq" / irq / "smp_affinity_list"
        previous[irq] = (name, path.read_text().strip())
    state = {"irqs": previous, "cpu": cpu, "usb_cpus": usb_cpus}
    if tid:
        state["vq"] = (tid, sorted(os.sched_getaffinity(tid)), os.sched_getscheduler(tid),
                       os.sched_getparam(tid).sched_priority)
        if sbus and RX_CPU.exists():
            state["rx"] = RX_CPU.read_text().strip()
    # ExecStopPost also runs after a failed ExecStartPost.
    STATE.write_text(json.dumps(state))
    for irq, (name, old) in previous.items():
        directory = PROC / "irq" / irq
        target = usb_cpus if name.startswith("xhci-hcd:") else cpu
        if old != target:
            (directory / "smp_affinity_list").write_text(target + "\n")
        # A single MSI interrupt may select just one CPU from the requested set.
        effective = (directory / "effective_affinity_list").read_text().strip()
        if effective != target and not (target == "6-7" and effective in ("6", "7")):
            raise ValueError(f"IRQ {irq} could not bind to CPU{target}")
    if tid:
        if "rx" in state:
            RX_CPU.write_text(cpu + "\n")
            if RX_CPU.read_text().strip() != cpu:
                raise ValueError("ttyS7 receive affinity did not take effect")
        os.sched_setaffinity(tid, {int(cpu)})
        os.sched_setscheduler(tid, os.SCHED_RR, os.sched_param(8))
        if (os.sched_getaffinity(tid) != {int(cpu)} or os.sched_getscheduler(tid) != os.SCHED_RR
                or os.sched_getparam(tid).sched_priority != 8):
            raise ValueError("vq0 affinity or RR priority did not take effect")
    print(f"Go2 {profile} CPU{cpu} USB={usb_cpus} IRQs={irqs} vq0={tid}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=("new_bigcore", "new_smallcore", "restore"))
    args = parser.parse_args()
    try:
        if args.profile == "restore":
            restore()
        else:
            apply(args.profile)
    except (OSError, ValueError, KeyError, yaml.YAMLError) as error:
        sys.exit(f"Go2 affinity: {error}")
