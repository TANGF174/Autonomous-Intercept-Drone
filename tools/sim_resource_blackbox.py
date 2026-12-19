#!/usr/bin/env python3
"""Low-overhead resource recorder and memory guard for Gazebo simulations."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import pathlib
import signal
import subprocess
import sys
import time
import re
from typing import Any


def read_text(path: str) -> str:
    try:
        return pathlib.Path(path).read_text(errors="replace")
    except OSError:
        return ""


def meminfo() -> dict[str, int]:
    values: dict[str, int] = {}
    for line in read_text("/proc/meminfo").splitlines():
        key, _, raw = line.partition(":")
        fields = raw.split()
        if fields and fields[0].isdigit():
            values[key] = int(fields[0])  # Values in /proc/meminfo are KiB.
    return values


def processes() -> dict[int, dict[str, Any]]:
    result: dict[int, dict[str, Any]] = {}
    for entry in pathlib.Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            stat = (entry / "stat").read_text().split()
            status = (entry / "status").read_text().splitlines()
            rss_kib = 0
            for line in status:
                if line.startswith("VmRSS:"):
                    rss_kib = int(line.split()[1])
                    break
            cmdline = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
            result[pid] = {
                "pid": pid,
                "ppid": int(stat[3]),
                "state": stat[2],
                "rss_mib": round(rss_kib / 1024, 1),
                "comm": stat[1].strip("()"),
                "cmd": cmdline[:500],
            }
        except (OSError, ValueError, IndexError):
            continue
    return result


def descendant_pids(root_pid: int, table: dict[int, dict[str, Any]]) -> set[int]:
    found = {root_pid}
    changed = True
    while changed:
        changed = False
        for pid, proc in table.items():
            if pid not in found and proc["ppid"] in found:
                found.add(pid)
                changed = True
    return found


def gpu_snapshot() -> dict[str, Any]:
    command = [
        "nvidia-smi",
        "--query-gpu=timestamp,name,temperature.gpu,utilization.gpu,memory.used,memory.total,power.draw",
        "--format=csv,noheader,nounits",
    ]
    try:
        completed = subprocess.run(command, capture_output=True, text=True, timeout=2, check=False)
        return {
            "ok": completed.returncode == 0,
            "value": (completed.stdout or completed.stderr).strip()[:1000],
        }
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "value": str(exc)}


def thermal_snapshot() -> dict[str, float]:
    values: dict[str, float] = {}
    for path in pathlib.Path("/sys/class/thermal").glob("thermal_zone*/temp"):
        try:
            values[path.parent.name] = round(int(path.read_text().strip()) / 1000, 1)
        except (OSError, ValueError):
            continue
    return values


def terminate_tree(root_pid: int, table: dict[int, dict[str, Any]]) -> list[int]:
    targets = descendant_pids(root_pid, table)
    ordered = sorted(targets, key=lambda pid: pid == root_pid)
    terminated: list[int] = []
    for pid in ordered:
        try:
            os.kill(pid, signal.SIGTERM)
            terminated.append(pid)
        except (ProcessLookupError, PermissionError):
            pass
    return terminated


def main() -> int:
    parser = argparse.ArgumentParser(description="Record simulation resources and stop Gazebo before global OOM")
    parser.add_argument("--pid", type=int, required=True, help="PID of the gz sim launcher")
    parser.add_argument("--log-dir", type=pathlib.Path, required=True)
    parser.add_argument("--label", default="", help="Short experiment label included in the log filename")
    parser.add_argument("--interval", type=float, default=2.0)
    parser.add_argument("--min-available-mib", type=int, default=3072)
    parser.add_argument("--max-tree-rss-mib", type=int, default=18432)
    parser.add_argument("--consecutive", type=int, default=3)
    parser.add_argument("--no-terminate", action="store_true", help="Record only; do not stop Gazebo")
    args = parser.parse_args()

    args.log_dir.mkdir(parents=True, exist_ok=True)
    stamp = dt.datetime.now().astimezone().strftime("%Y%m%d-%H%M%S")
    label = re.sub(r"[^A-Za-z0-9._-]+", "-", args.label).strip("-.")
    label_part = f"-{label}" if label else ""
    log_path = args.log_dir / f"resource{label_part}-{stamp}.jsonl"
    latest_path = args.log_dir / "LATEST"
    latest_path.write_text(str(log_path) + "\n")

    low_count = 0
    sample_number = 0
    with log_path.open("a", buffering=1) as output:
        header = {
            "type": "start",
            "time": dt.datetime.now().astimezone().isoformat(),
            "watch_pid": args.pid,
            "label": args.label,
            "interval_seconds": args.interval,
            "min_available_mib": args.min_available_mib,
            "max_tree_rss_mib": args.max_tree_rss_mib,
            "terminate_enabled": not args.no_terminate,
            "kernel": read_text("/proc/version").strip(),
        }
        output.write(json.dumps(header, ensure_ascii=False) + "\n")
        output.flush()
        os.fsync(output.fileno())

        while True:
            table = processes()
            if args.pid not in table:
                event = {"type": "exit", "time": dt.datetime.now().astimezone().isoformat(), "reason": "watched process exited"}
                output.write(json.dumps(event, ensure_ascii=False) + "\n")
                output.flush()
                os.fsync(output.fileno())
                break

            tree_ids = descendant_pids(args.pid, table)
            tree = sorted((table[pid] for pid in tree_ids if pid in table), key=lambda item: item["rss_mib"], reverse=True)
            tree_rss_mib = round(sum(item["rss_mib"] for item in tree), 1)
            mem = meminfo()
            available_mib = round(mem.get("MemAvailable", 0) / 1024, 1)
            swap_free_mib = round(mem.get("SwapFree", 0) / 1024, 1)
            unsafe = available_mib < args.min_available_mib or tree_rss_mib > args.max_tree_rss_mib
            low_count = low_count + 1 if unsafe else 0

            sample: dict[str, Any] = {
                "type": "sample",
                "time": dt.datetime.now().astimezone().isoformat(),
                "loadavg": read_text("/proc/loadavg").strip(),
                "memory": {
                    "available_mib": available_mib,
                    "swap_free_mib": swap_free_mib,
                    "dirty_mib": round(mem.get("Dirty", 0) / 1024, 1),
                },
                "pressure": {
                    "cpu": read_text("/proc/pressure/cpu").strip(),
                    "memory": read_text("/proc/pressure/memory").strip(),
                    "io": read_text("/proc/pressure/io").strip(),
                },
                "simulation_tree_rss_mib": tree_rss_mib,
                "simulation_processes": tree[:20],
                "top_rss": sorted(table.values(), key=lambda item: item["rss_mib"], reverse=True)[:15],
            }
            if sample_number % max(1, round(10 / args.interval)) == 0:
                sample["gpu"] = gpu_snapshot()
                sample["temperatures_c"] = thermal_snapshot()
            output.write(json.dumps(sample, ensure_ascii=False) + "\n")
            output.flush()

            if low_count >= args.consecutive:
                reason = (
                    f"available memory {available_mib} MiB, simulation tree RSS {tree_rss_mib} MiB; "
                    f"thresholds are {args.min_available_mib} MiB minimum available and "
                    f"{args.max_tree_rss_mib} MiB maximum tree RSS"
                )
                killed = [] if args.no_terminate else terminate_tree(args.pid, table)
                event = {
                    "type": "memory_guard",
                    "time": dt.datetime.now().astimezone().isoformat(),
                    "reason": reason,
                    "terminated_pids": killed,
                }
                output.write(json.dumps(event, ensure_ascii=False) + "\n")
                output.flush()
                os.fsync(output.fileno())
                print(f"仿真内存保护已触发：{reason}", file=sys.stderr, flush=True)
                return 2

            sample_number += 1
            if sample_number % max(1, round(10 / args.interval)) == 0:
                os.fsync(output.fileno())
            time.sleep(args.interval)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
