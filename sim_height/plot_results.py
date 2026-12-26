#!/usr/bin/env python3
"""Zero-dependency SVG plotter for sim_height CSV flight logs.

Generates a clean multi-panel SVG report comparing:
  Panel 1: Side profile Z(x) — True terrain, Estimated Ground Zg, True UAV Altitude
           (multi_ref vs optional px4_rng_fusion / terrain_follow baseline)
  Panel 2: Time series — World Z, EKF Z, Downward Laser AGL, Estimated Ground Zg
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
from typing import Dict, List, Tuple


def load_csv(path: str) -> List[Dict[str, str]]:
    with open(path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def polyline(points: List[Tuple[float, float]]) -> str:
    return " ".join(f"{x:.1f},{y:.1f}" for x, y in points)


def terrain_profile_points(x_min: float, x_max: float) -> List[Tuple[float, float]]:
    pts = [
        (x_min, 0.0),
        (-1.5, 0.0), (-1.5, 1.50), (1.5, 1.50), (1.5, 0.0),
        (4.8, 0.0), (4.8, 0.80), (7.2, 0.80), (7.2, 0.0),
        (9.2, 0.0), (13.2, 1.20), (16.2, 1.20), (16.2, 0.0),
        (x_max, 0.0),
    ]
    return pts


def render_svg(
    primary_path: str,
    compare_path: str | None,
    out_svg: str,
) -> None:
    rows1 = load_csv(primary_path)
    rows2 = load_csv(compare_path) if compare_path else []

    W, H = 1120, 760
    # Panel 1: Side profile Z vs X
    p1 = dict(x0=80, y0=55, w=990, h=300, xmin=-2.0, xmax=17.0, ymin=-0.1, ymax=3.4)
    # Panel 2: Time series of primary run
    t_max = max(float(r["t_s"]) for r in rows1) if rows1 else 30.0
    p2 = dict(x0=80, y0=425, w=990, h=280, xmin=0.0, xmax=max(10.0, t_max), ymin=-0.1, ymax=3.4)

    def map_pt(p: Dict[str, float], x: float, y: float) -> Tuple[float, float]:
        sx = p["x0"] + (x - p["xmin"]) / (p["xmax"] - p["xmin"]) * p["w"]
        sy = p["y0"] + p["h"] - (y - p["ymin"]) / (p["ymax"] - p["ymin"]) * p["h"]
        return (max(p["x0"], min(p["x0"] + p["w"], sx)), max(p["y0"], min(p["y0"] + p["h"], sy)))

    lines: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<style>text { font-family: "DejaVu Sans", sans-serif; fill: #1f2937; }</style>',
        f'<text x="80" y="30" font-size="18" font-weight="bold">PX4 SITL + Gazebo Downward Lidar Height-Reference Experiment</text>',
    ]

    # Helper to draw axes & grid
    def draw_panel(p: Dict[str, float], title: str, xlabel: str, ylabel: str, xticks: List[float], yticks: List[float]) -> None:
        lines.append(f'<text x="{p["x0"]}" y="{p["y0"] - 10}" font-size="13" font-weight="bold">{title}</text>')
        lines.append(
            f'<rect x="{p["x0"]}" y="{p["y0"]}" width="{p["w"]}" height="{p["h"]}" '
            'fill="#f8fafc" stroke="#94a3b8" stroke-width="1"/>'
        )
        for xv in xticks:
            gx, _ = map_pt(p, xv, p["ymin"])
            lines.append(f'<line x1="{gx:.1f}" y1="{p["y0"]}" x2="{gx:.1f}" y2="{p["y0"] + p["h"]}" stroke="#e2e8f0" stroke-width="1"/>')
            lines.append(f'<text x="{gx:.1f}" y="{p["y0"] + p["h"] + 18}" font-size="11" text-anchor="middle">{xv:g}</text>')
        for yv in yticks:
            _, gy = map_pt(p, p["xmin"], yv)
            lines.append(f'<line x1="{p["x0"]}" y1="{gy:.1f}" x2="{p["x0"] + p["w"]}" y2="{gy:.1f}" stroke="#e2e8f0" stroke-width="1"/>')
            lines.append(f'<text x="{p["x0"] - 8}" y="{gy + 4:.1f}" font-size="11" text-anchor="end">{yv:.1f}</text>')
        lines.append(f'<text x="{p["x0"] + p["w"] / 2:.1f}" y="{p["y0"] + p["h"] + 36}" font-size="12" text-anchor="middle">{xlabel}</text>')
        lines.append(
            f'<text x="24" y="{p["y0"] + p["h"] / 2:.1f}" font-size="12" text-anchor="middle" '
            f'transform="rotate(-90 24 {p["y0"] + p["h"] / 2:.1f})">{ylabel}</text>'
        )

    draw_panel(
        p1,
        "1. Side Profile Z(x): True Terrain vs Estimated Ground vs UAV Trajectory",
        "Horizontal Position X (East, m)",
        "World Height Z (m)",
        [-2, 0, 1.5, 4.8, 7.2, 9.2, 13.2, 16.2],
        [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0],
    )

    # Shaded true terrain
    terr = [map_pt(p1, x, z) for x, z in terrain_profile_points(p1["xmin"], p1["xmax"])]
    lines.append(f'<polygon points="{polyline(terr)}" fill="#cbd5e1" fill-opacity="0.7" stroke="#475569" stroke-width="2"/>')

    # Terrain labels
    for lx, lz, txt in [
        (0.0, 0.72, "Dock 1.50m"),
        (6.0, 0.38, "Box 0.80m"),
        (11.3, 0.30, "Ramp 0->1.2m"),
        (14.7, 0.58, "Upper Pad 1.20m"),
    ]:
        px, py = map_pt(p1, lx, lz)
        lines.append(f'<text x="{px:.1f}" y="{py:.1f}" font-size="10.5" text-anchor="middle" fill="#334155">{txt}</text>')

    # Primary estimated ground Zg(x)
    zg1 = [map_pt(p1, float(r["truth_x"]), float(r["est_ground_z"])) for r in rows1 if r["range_valid"] == "1"]
    if zg1:
        lines.append(f'<polyline points="{polyline(zg1)}" fill="none" stroke="#16a34a" stroke-width="2" stroke-dasharray="6,3"/>')

    # Primary true drone trajectory Z(x)
    uav1 = [map_pt(p1, float(r["truth_x"]), float(r["truth_z_skids"])) for r in rows1]
    if uav1:
        lines.append(f'<polyline points="{polyline(uav1)}" fill="none" stroke="#2563eb" stroke-width="2.8"/>')

    # Optional compare trajectory (e.g. px4_rng_fusion)
    if rows2:
        uav2 = [map_pt(p1, float(r["truth_x"]), float(r["truth_z_skids"])) for r in rows2]
        lines.append(f'<polyline points="{polyline(uav2)}" fill="none" stroke="#dc2626" stroke-width="2.5" stroke-dasharray="8,4"/>')

    # Mark step jumps on Panel 1
    for r in rows1:
        if r["terrain_state"] in ("STEP_DOWN", "STEP_UP"):
            jx, jy = map_pt(p1, float(r["truth_x"]), float(r["est_ground_z"]))
            color = "#ea580c" if r["terrain_state"] == "STEP_UP" else "#9333ea"
            lines.append(f'<circle cx="{jx:.1f}" cy="{jy:.1f}" r="5" fill="{color}" stroke="#ffffff" stroke-width="1.5"/>')

    # Legend for Panel 1
    leg1 = [
        ("#2563eb", "", f"Multi-Ref UAV True Z ({os.path.basename(primary_path)})"),
        ("#16a34a", "6,3", "Estimated Ground Zg (HeightEstimator)"),
        ("#475569", "", "True Terrain Profile"),
    ]
    if rows2:
        leg1.append(("#dc2626", "8,4", f"Compare UAV True Z ({os.path.basename(compare_path)})"))
    for idx, (col, dash, label) in enumerate(leg1):
        ly = p1["y0"] + 16 + idx * 17
        lx = p1["x0"] + 16
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 26}" y2="{ly}" stroke="{col}" stroke-width="2.6"{da}/>')
        lines.append(f'<text x="{lx + 34}" y="{ly + 4}" font-size="11">{label}</text>')

    # Panel 2: Time Series for primary run
    step_t = max(5.0, round(p2["xmax"] / 10.0 / 5.0) * 5.0)
    t_ticks = [round(i * step_t, 1) for i in range(int(p2["xmax"] / step_t) + 1)]
    draw_panel(
        p2,
        f"2. Time Series ({os.path.basename(primary_path)}): World Z vs Laser AGL vs Estimated Ground Zg",
        "Time (s)",
        "Height / Distance (m)",
        t_ticks,
        [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0],
    )

    series = [
        ("truth_z_skids", "#2563eb", "", "UAV True World Z"),
        ("cmd_z_world", "#0ea5e9", "4,3", "Commanded World Z"),
        ("est_agl_m", "#f59e0b", "", "Laser AGL (compensated)"),
        ("est_ground_z", "#16a34a", "", "Estimated Ground Zg"),
        ("true_terrain_z", "#64748b", "5,4", "True Terrain Zg"),
    ]
    for key, col, dash, _ in series:
        pts = [map_pt(p2, float(r["t_s"]), float(r[key])) for r in rows1]
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<polyline points="{polyline(pts)}" fill="none" stroke="{col}" stroke-width="2.1"{da}/>')

    for idx, (_, col, dash, label) in enumerate(series):
        ly = p2["y0"] + 16 + idx * 17
        lx = p2["x0"] + 16
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 26}" y2="{ly}" stroke="{col}" stroke-width="2.2"{da}/>')
        lines.append(f'<text x="{lx + 34}" y="{ly + 4}" font-size="11">{label}</text>')

    lines.append("</svg>")
    os.makedirs(os.path.dirname(out_svg) or ".", exist_ok=True)
    with open(out_svg, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[PLOT] Wrote SVG report -> {out_svg}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("primary_csv")
    parser.add_argument("--compare", default=None)
    parser.add_argument("-o", "--out", default="sim_height/logs/report.svg")
    args = parser.parse_args()
    render_svg(args.primary_csv, args.compare, args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
