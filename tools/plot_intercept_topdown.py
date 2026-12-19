#!/usr/bin/env python3
"""Plot the rocket and target top-down tracks from the latest intercept logs."""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


TIMESTAMP_RE = r"\[(\d+\.\d+)\]"
ROCKET_RE = re.compile(
    TIMESTAMP_RE + r".*\[(?:CAPTURE|GUIDANCE_ACTIVE)\].*NED=\(([-\d.]+),([-\d.]+),([-\d.]+)\)"
)
TARGET_RE = re.compile(
    TIMESTAMP_RE + r".*One-way target:.*measured \(X,Y\)=\(([-\d.]+),([-\d.]+)\)m"
)
LAUNCH_RE = re.compile(TIMESTAMP_RE + r".*LAUNCH：")
HIT_RE = re.compile(TIMESTAMP_RE + r".*拦截流程成功：真值距离 ([\d.]+) m")


def first_match(path: Path, pattern: re.Pattern[str]) -> re.Match[str]:
    for line in path.read_text(errors="replace").splitlines():
        match = pattern.search(line)
        if match:
            return match
    raise RuntimeError(f"No match for {pattern.pattern!r} in {path}")


def parse_track(path: Path, pattern: re.Pattern[str]) -> list[tuple[float, ...]]:
    rows: list[tuple[float, ...]] = []
    for line in path.read_text(errors="replace").splitlines():
        match = pattern.search(line)
        if match:
            rows.append(tuple(float(value) for value in match.groups()))
    if not rows:
        raise RuntimeError(f"No track samples found in {path}")
    return rows


def interp_xy(track: list[tuple[float, ...]], timestamp: float) -> tuple[float, float]:
    if timestamp <= track[0][0]:
        return track[0][1], track[0][2]
    for left, right in zip(track, track[1:]):
        if left[0] <= timestamp <= right[0]:
            ratio = (timestamp - left[0]) / (right[0] - left[0])
            return (
                left[1] + ratio * (right[1] - left[1]),
                left[2] + ratio * (right[2] - left[2]),
            )
    return track[-1][1], track[-1][2]


def draw_target_aligned_clean(
    output: Path,
    rocket: list[tuple[float, ...]],
    target: list[tuple[float, ...]],
    hit_t: float,
    hit_distance: float,
) -> None:
    """Draw a compact plot whose horizontal axis follows target motion."""
    target_dn = target[-1][1] - target[0][1]
    target_de = target[-1][2] - target[0][2]
    target_length = math.hypot(target_dn, target_de)
    if target_length < 1e-6:
        raise RuntimeError("Target track is too short to define an aligned frame")
    along_n = target_dn / target_length
    along_e = target_de / target_length
    origin_n, origin_e = target[0][1], target[0][2]

    def aligned(row: tuple[float, ...]) -> tuple[float, float]:
        dn = row[1] - origin_n
        de = row[2] - origin_e
        along = dn * along_n + de * along_e
        cross = -dn * along_e + de * along_n
        return along, cross

    rocket_xy = [aligned(row) for row in rocket]
    target_xy = [aligned(row) for row in target]
    rocket_hit = aligned((hit_t, *interp_xy(rocket, hit_t)))
    target_hit = aligned((hit_t, *interp_xy(target, hit_t)))

    width, height = 1500, 820
    left, right, top, bottom = 115, 55, 85, 100
    plot_w, plot_h = width - left - right, height - top - bottom
    all_x = [p[0] for p in rocket_xy + target_xy]
    all_y = [p[1] for p in rocket_xy + target_xy]
    x_min, x_max = min(all_x) - 15.0, max(all_x) + 15.0
    y_min, y_max = min(all_y) - 15.0, max(all_y) + 15.0

    # Slightly compress the along-track direction while preserving metre labels.
    x_mid = 0.5 * (x_min + x_max)
    shown_x_range = (x_max - x_min) / 0.90
    x_min, x_max = x_mid - 0.5 * shown_x_range, x_mid + 0.5 * shown_x_range

    # Keep the cross-track axis at its original, uncompressed scale.
    y_mid = 0.5 * (y_min + y_max)
    shown_y_range = y_max - y_min
    y_min, y_max = y_mid - 0.5 * shown_y_range, y_mid + 0.5 * shown_y_range
    x_scale = plot_w / (x_max - x_min)
    y_scale = plot_h / (y_max - y_min)

    def point(x: float, y: float) -> tuple[float, float]:
        return left + (x - x_min) * x_scale, top + (y_max - y) * y_scale

    font_path = "/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc"
    font_bold_path = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
    font = ImageFont.truetype(font_path, 22)
    small = ImageFont.truetype(font_path, 19)
    title_font = ImageFont.truetype(font_bold_path, 31)

    image = Image.new("RGB", (width, height), "#fbfcfe")
    draw = ImageDraw.Draw(image)
    draw.rectangle(
        (left, top, width - right, height - bottom),
        fill="white",
        outline="#aab3bf",
        width=2,
    )

    grid_step = 50.0
    grid_x = math.ceil(x_min / grid_step) * grid_step
    while grid_x <= x_max:
        px, _ = point(grid_x, 0.0)
        draw.line((px, top, px, height - bottom), fill="#e7ebf0", width=1)
        label = f"{grid_x:.0f}"
        box = draw.textbbox((0, 0), label, font=small)
        draw.text((px - (box[2] - box[0]) / 2, height - bottom + 10), label, font=small, fill="#46515d")
        grid_x += grid_step
    grid_y = math.ceil(y_min / grid_step) * grid_step
    while grid_y <= y_max:
        _, py = point(0.0, grid_y)
        draw.line((left, py, width - right, py), fill="#e7ebf0", width=1)
        label = f"{grid_y:.0f}"
        box = draw.textbbox((0, 0), label, font=small)
        draw.text((left - 12 - (box[2] - box[0]), py - 10), label, font=small, fill="#46515d")
        grid_y += grid_step

    rocket_points = [point(*xy) for xy in rocket_xy]
    target_points = [point(*xy) for xy in target_xy]
    draw.line(target_points, fill="#d32f2f", width=6, joint="curve")
    draw.line(rocket_points, fill="#1565c0", width=6, joint="curve")

    launch_px = point(*rocket_xy[0])
    hit_mid = (
        0.5 * (rocket_hit[0] + target_hit[0]),
        0.5 * (rocket_hit[1] + target_hit[1]),
    )
    hit_px = point(*hit_mid)
    draw.polygon(
        [
            (launch_px[0], launch_px[1] - 12),
            (launch_px[0] - 11, launch_px[1] + 9),
            (launch_px[0] + 11, launch_px[1] + 9),
        ],
        fill="#1565c0",
        outline="white",
    )
    draw.ellipse(
        (hit_px[0] - 11, hit_px[1] - 11, hit_px[0] + 11, hit_px[1] + 11),
        fill="#2e7d32",
        outline="white",
        width=3,
    )
    draw.text((hit_px[0] - 150, hit_px[1] - 34), f"命中 {hit_distance:.2f} m", font=font, fill="#1b5e20")

    title = "最新成功拦截轨迹"
    title_box = draw.textbbox((0, 0), title, font=title_font)
    draw.text(((width - title_box[2]) / 2, 25), title, font=title_font, fill="#1f2933")
    x_label = "沿目标航向 / m  →"
    x_box = draw.textbbox((0, 0), x_label, font=font)
    draw.text(((width - x_box[2]) / 2, height - 55), x_label, font=font, fill="#263238")
    draw.text((18, 35), "横向 / m", font=font, fill="#263238")

    legend_x, legend_y = width - right - 330, top + 22
    draw.line((legend_x, legend_y, legend_x + 45, legend_y), fill="#1565c0", width=6)
    draw.text((legend_x + 57, legend_y - 13), "小火箭", font=small, fill="#263238")
    draw.line((legend_x + 165, legend_y, legend_x + 210, legend_y), fill="#d32f2f", width=6)
    draw.text((legend_x + 222, legend_y - 13), "目标无人机", font=small, fill="#263238")

    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)
    print(output.resolve())


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--launch-log", type=Path, default=Path("rocket_launch_manager.log"))
    parser.add_argument("--guidance-log", type=Path, default=Path("rocket_intercept_guidance.log"))
    parser.add_argument("--target-log", type=Path, default=Path("rocket_intercept_target_control.log"))
    parser.add_argument("--output", type=Path, default=Path("latest_intercept_topdown.png"))
    parser.add_argument("--target-origin-north", type=float, default=300.0)
    parser.add_argument("--target-origin-east", type=float, default=206.0)
    args = parser.parse_args()

    launch_t = float(first_match(args.launch_log, LAUNCH_RE).group(1))
    hit_match = first_match(args.guidance_log, HIT_RE)
    hit_t = float(hit_match.group(1))
    hit_distance = float(hit_match.group(2))

    rocket_all = parse_track(args.launch_log, ROCKET_RE)
    target_all = [
        (row[0], row[1] + args.target_origin_north, row[2] + args.target_origin_east)
        for row in parse_track(args.target_log, TARGET_RE)
    ]
    rocket_hit = interp_xy(rocket_all, hit_t)
    target_hit = interp_xy(target_all, hit_t)
    target_launch = interp_xy(target_all, launch_t)

    rocket = [(launch_t, 0.0, 0.0)] + [row[:3] for row in rocket_all if launch_t <= row[0] <= hit_t]
    rocket.append((hit_t, rocket_hit[0], rocket_hit[1]))
    target = [(launch_t, target_launch[0], target_launch[1])]
    target.extend(row[:3] for row in target_all if launch_t <= row[0] <= hit_t)
    target.append((hit_t, target_hit[0], target_hit[1]))

    draw_target_aligned_clean(args.output, rocket, target, hit_t, hit_distance)


if __name__ == "__main__":
    main()
