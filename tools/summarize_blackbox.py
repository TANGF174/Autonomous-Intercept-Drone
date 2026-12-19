#!/usr/bin/env python3
"""Print compact, comparable summaries of simulation blackbox JSONL logs."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import pathlib
import statistics
import sys
from typing import Any


def parse_time(value: str) -> dt.datetime:
    return dt.datetime.fromisoformat(value)


def process_role_rss(sample: dict[str, Any], command: str) -> float:
    return sum(
        float(proc.get("rss_mib", 0))
        for proc in sample.get("simulation_processes", [])
        if str(proc.get("cmd", "")).strip().lower() == command
    )


def linear_slope(samples: list[dict[str, Any]]) -> float:
    origin = parse_time(samples[0]["time"])
    xs = [(parse_time(item["time"]) - origin).total_seconds() for item in samples]
    ys = [float(item["simulation_tree_rss_mib"]) for item in samples]
    x_mean = statistics.fmean(xs)
    y_mean = statistics.fmean(ys)
    denominator = sum((x - x_mean) ** 2 for x in xs)
    if denominator == 0:
        return 0.0
    return sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys)) / denominator


def summarize(path: pathlib.Path) -> dict[str, Any]:
    records = []
    with path.open(errors="replace") as stream:
        for line_number, line in enumerate(stream, 1):
            try:
                records.append(json.loads(line))
            except json.JSONDecodeError:
                print(f"警告：忽略 {path}:{line_number} 的不完整记录", file=sys.stderr)

    header = next((item for item in records if item.get("type") == "start"), {})
    samples = [item for item in records if item.get("type") == "sample"]
    event = next((item for item in reversed(records) if item.get("type") != "sample"), header)
    if not samples:
        raise ValueError("没有 sample 记录")

    first, last = samples[0], samples[-1]
    duration = (parse_time(last["time"]) - parse_time(first["time"])).total_seconds()
    return {
        "file": str(path),
        "label": header.get("label") or "-",
        "seconds": duration,
        "start_mib": float(first["simulation_tree_rss_mib"]),
        "end_mib": float(last["simulation_tree_rss_mib"]),
        "max_mib": max(float(item["simulation_tree_rss_mib"]) for item in samples),
        # Ignore one-time renderer initialization; a leak is visible in the
        # steady-state half of the run, while normal startup allocations are not.
        "slope_mib_s": linear_slope(samples[len(samples) // 2 :]),
        "last_server_mib": process_role_rss(last, "gz sim server"),
        "last_gui_mib": process_role_rss(last, "gz sim gui"),
        "event": event.get("type", "unknown"),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Summarize one or more simulation blackbox logs")
    parser.add_argument("logs", nargs="+", type=pathlib.Path)
    args = parser.parse_args()

    print("label                 sec   startMiB     endMiB     maxMiB tailMiB/s serverMiB   guiMiB  result")
    for path in args.logs:
        try:
            row = summarize(path)
        except (OSError, ValueError) as exc:
            print(f"无法汇总 {path}: {exc}", file=sys.stderr)
            continue
        print(
            f"{row['label'][:20]:20} {row['seconds']:5.0f} {row['start_mib']:10.1f} "
            f"{row['end_mib']:10.1f} {row['max_mib']:10.1f} {row['slope_mib_s']:7.1f} "
            f"{row['last_server_mib']:10.1f} {row['last_gui_mib']:8.1f}  {row['event']}"
        )
        print(f"  {row['file']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
