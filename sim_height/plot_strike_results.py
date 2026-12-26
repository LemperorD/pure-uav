#!/usr/bin/env python3
"""Zero-dependency SVG plotter for RMUC2025 High-Relief Tower + Armor Strike runs."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from typing import Dict, List, Tuple


DOCK_X, DOCK_Y = 2.0, 13.3
PLATE_X, PLATE_Y, PLATE_Z = 21.0, 5.5, 1.35
DIAG_LEN = math.hypot(PLATE_X - DOCK_X, PLATE_Y - DOCK_Y)
DIAG_UX = (PLATE_X - DOCK_X) / DIAG_LEN
DIAG_UY = (PLATE_Y - DOCK_Y) / DIAG_LEN


def load_csv(path: str) -> List[Dict[str, str]]:
    with open(path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def polyline(pts: List[Tuple[float, float]]) -> str:
    return " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)


def diagonal_terrain_profile() -> List[Tuple[float, float]]:
    path = "sim_height/rmuc2025_terrain.json"
    if not os.path.exists(path):
        return [(0.0, 0.2), (22.0, 0.2)]
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    res, grid = d["res"], d["grid"]
    pts = [(-0.5, 0.0)]
    for i in range(0, 90):
        s = -0.5 + i * 0.25
        x = DOCK_X + s * DIAG_UX
        y = DOCK_Y + s * DIAG_UY
        ix = max(0, min(d["nx"] - 1, int(x / res)))
        iy = max(0, min(d["ny"] - 1, int(y / res)))
        pts.append((s, grid[iy][ix]))
    pts.append((22.0, 0.0))
    return pts


def render_strike_svg(primary_csv: str, compare_csv: str | None, out_svg: str) -> None:
    rows1 = load_csv(primary_csv)
    rows2 = load_csv(compare_csv) if compare_csv else []

    W, H = 1180, 820
    p1 = dict(x0=80, y0=60, w=1040, h=320, xmin=-0.5, xmax=22.0, ymin=0.0, ymax=5.2)
    t_max = max([float(r["t_s"]) for r in rows1] + [float(r["t_s"]) for r in rows2] + [40.0])
    p2 = dict(x0=80, y0=450, w=1040, h=305, xmin=0.0, xmax=t_max, ymin=-1.0, ymax=5.2)

    def map_pt(p: Dict[str, float], x: float, y: float) -> Tuple[float, float]:
        sx = p["x0"] + (x - p["xmin"]) / (p["xmax"] - p["xmin"]) * p["w"]
        sy = p["y0"] + p["h"] - (y - p["ymin"]) / (p["ymax"] - p["ymin"]) * p["h"]
        return (
            max(p["x0"], min(p["x0"] + p["w"], sx)),
            max(p["y0"], min(p["y0"] + p["h"], sy)),
        )

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<style>text { font-family: "DejaVu Sans", sans-serif; fill: #1f2937; }</style>',
        '<text x="80" y="30" font-size="18" font-weight="bold">RMUC2025 High-Relief Diagonal (3.45m Tower) + Live YOLO26n Armor Plate Strike</text>',
    ]

    def draw_axes(p, subtitle, xlabel, ylabel, xticks, yticks):
        lines.append(f'<text x="{p["x0"]}" y="{p["y0"] - 10}" font-size="13" font-weight="bold">{subtitle}</text>')
        lines.append(f'<rect x="{p["x0"]}" y="{p["y0"]}" width="{p["w"]}" height="{p["h"]}" fill="#f8fafc" stroke="#94a3b8"/>')
        for xv in xticks:
            gx, _ = map_pt(p, xv, p["ymin"])
            lines.append(f'<line x1="{gx:.1f}" y1="{p["y0"]}" x2="{gx:.1f}" y2="{p["y0"] + p["h"]}" stroke="#e2e8f0"/>')
            lines.append(f'<text x="{gx:.1f}" y="{p["y0"] + p["h"] + 18}" font-size="11" text-anchor="middle">{xv:g}</text>')
        for yv in yticks:
            _, gy = map_pt(p, p["xmin"], yv)
            lines.append(f'<line x1="{p["x0"]}" y1="{gy:.1f}" x2="{p["x0"] + p["w"]}" y2="{gy:.1f}" stroke="#e2e8f0"/>')
            lines.append(f'<text x="{p["x0"] - 8}" y="{gy + 4:.1f}" font-size="11" text-anchor="end">{yv:.1f}</text>')
        lines.append(f'<text x="{p["x0"] + p["w"] / 2:.1f}" y="{p["y0"] + p["h"] + 38}" font-size="12" text-anchor="middle">{xlabel}</text>')
        lines.append(f'<text x="24" y="{p["y0"] + p["h"] / 2:.1f}" font-size="12" text-anchor="middle" transform="rotate(-90 24 {p["y0"] + p["h"] / 2:.1f})">{ylabel}</text>')

    draw_axes(
        p1,
        "1. Diagonal Side Profile Z(s): NW Dock (1.30m) -> Valley (0.20m) -> Center Tower (3.45m) -> Red Armor Plate (Z=1.35m)",
        "Diagonal Distance s from NW Dock (m)",
        "World Altitude Z (m)",
        [0, 2, 5, 8, 11, 14, 17, 20.5],
        [0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
    )

    terr = [map_pt(p1, s, z) for s, z in diagonal_terrain_profile()]
    lines.append(f'<polygon points="{polyline(terr)}" fill="#cbd5e1" fill-opacity="0.8" stroke="#475569" stroke-width="1.8"/>')

    # Draw Red Armor Plate physical box at s=20.54, Z=1.35
    ax0, ay1 = map_pt(p1, DIAG_LEN - 0.15, 0.20)
    ax1, ay0 = map_pt(p1, DIAG_LEN + 0.15, 1.10)
    lines.append(f'<rect x="{ax0:.1f}" y="{ay0:.1f}" width="{ax1-ax0:.1f}" height="{ay1-ay0:.1f}" fill="#334155"/>')
    px0, py1 = map_pt(p1, DIAG_LEN - 0.12, PLATE_Z - 0.22)
    px1, py0 = map_pt(p1, DIAG_LEN + 0.12, PLATE_Z + 0.22)
    lines.append(f'<rect x="{px0:.1f}" y="{py0:.1f}" width="{px1-px0:.1f}" height="{py1-py0:.1f}" fill="#ef4444" stroke="#991b1b" stroke-width="2"/>')
    lines.append(f'<text x="{px0 - 6:.1f}" y="{py0 - 8:.1f}" font-size="11" font-weight="bold" text-anchor="end" fill="#b91c1c">Red Armor Plate (Z=1.35m)</text>')

    for lx, lz, txt in [(0.3, 0.60, "NW Dock 1.30m"), (7.5, 0.08, "Valley 0.20m"), (14.0, 1.65, "Center Tower 3.45m")]:
        tx, ty = map_pt(p1, lx, lz)
        lines.append(f'<text x="{tx:.1f}" y="{ty:.1f}" font-size="10.5" text-anchor="middle" fill="#334155">{txt}</text>')

    # Trajectories (fuselage center = skids + 0.22 for strike visibility)
    uav1 = [map_pt(p1, float(r["s_true"]), float(r["truth_z_skids"]) + 0.22) for r in rows1]
    lines.append(f'<polyline points="{polyline(uav1)}" fill="none" stroke="#16a34a" stroke-width="2.6"/>')

    if rows2:
        uav2 = [map_pt(p1, float(r["s_true"]), float(r["truth_z_skids"]) + 0.22) for r in rows2]
        lines.append(f'<polyline points="{polyline(uav2)}" fill="none" stroke="#f59e0b" stroke-width="2.4" stroke-dasharray="7,4"/>')

    # Mark first physical Contact hit on primary
    for r in rows1:
        if int(r["contact_hits"]) > 0:
            hx, hy = map_pt(p1, float(r["s_true"]), float(r["truth_z_skids"]) + 0.22)
            lines.append(f'<circle cx="{hx:.1f}" cy="{hy:.1f}" r="7" fill="#dc2626" stroke="#ffffff" stroke-width="2"/>')
            lines.append(f'<text x="{hx - 10:.1f}" y="{hy - 12:.1f}" font-size="11" font-weight="bold" text-anchor="end" fill="#dc2626">CONTACT HIT!</text>')
            break

    leg1 = [("#16a34a", "", "Full Fusion (VIO + Optical Flow + JointBiasHeightEstimator + Laser)")]
    if rows2:
        leg1.append(("#f59e0b", "7,4", "Pure VIO Strike (No laser height fusion, same VIO Z-drift)"))
    for idx, (col, dash, lbl) in enumerate(leg1):
        ly = p1["y0"] + 18 + idx * 18
        lx = p1["x0"] + 16
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 28}" y2="{ly}" stroke="{col}" stroke-width="2.6"{da}/>')
        lines.append(f'<text x="{lx + 36}" y="{ly + 4}" font-size="11.5">{lbl}</text>')

    # Panel 2: Full Fusion time series (True Z, Raw drifted VIO Z, Bias-corrected Z, Online b_vio)
    step_t = max(5.0, round(p2["xmax"] / 10.0 / 5.0) * 5.0)
    t_ticks = [round(i * step_t, 1) for i in range(int(p2["xmax"] / step_t) + 1)]
    draw_axes(
        p2,
        "2. Full Fusion Time Series: True Z vs Raw Drifted VIO Z vs Bias-Corrected Z vs Online b_vio",
        "Time (s)",
        "Altitude / Bias (m)",
        t_ticks,
        [-1.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
    )
    sers = [
        ("truth_z_skids", "#16a34a", "", "True UAV Skids Z"),
        ("ekf_z_world", "#dc2626", "5,3", "Raw Drifted VIO/EKF Z"),
        ("corr_z_world", "#2563eb", "", "Bias-Corrected World Z (JointBias)"),
        ("est_vio_bias_z", "#9333ea", "4,2", "Estimated VIO Drift Bias b_vio"),
        ("true_terrain_z", "#64748b", "6,3", "True RMUC2025 Terrain Zg (3.45m tower)"),
    ]
    for key, col, dash, _ in sers:
        pts = [map_pt(p2, float(r["t_s"]), float(r[key])) for r in rows1]
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<polyline points="{polyline(pts)}" fill="none" stroke="{col}" stroke-width="2.1"{da}/>')

    for idx, (_, col, dash, lbl) in enumerate(sers):
        ly = p2["y0"] + 18 + idx * 17
        lx = p2["x0"] + 16
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 26}" y2="{ly}" stroke="{col}" stroke-width="2.3"{da}/>')
        lines.append(f'<text x="{lx + 34}" y="{ly + 4}" font-size="11">{lbl}</text>')

    lines.append("</svg>")
    os.makedirs(os.path.dirname(out_svg) or ".", exist_ok=True)
    with open(out_svg, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[PLOT] Wrote strike SVG -> {out_svg}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("primary_csv")
    parser.add_argument("--compare", default=None)
    parser.add_argument("-o", "--out", default="sim_height/logs_strike/rmuc_strike_report.svg")
    args = parser.parse_args()
    render_strike_svg(args.primary_csv, args.compare, args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
