#!/usr/bin/env python3
"""Zero-dependency SVG plotter for RMUC2025 NO-GPS experiments (Stages 2, 3, and 4 A/B/C/D)."""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from typing import Dict, List, Optional, Tuple


def load_csv(path: str) -> List[Dict[str, str]]:
    with open(path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def polyline(pts: List[Tuple[float, float]]) -> str:
    return " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)


def load_rmuc_corridor_profile(y_val: float = 13.05) -> List[Tuple[float, float]]:
    path = "sim_height/rmuc2025_terrain.json"
    if not os.path.exists(path):
        return [(0.0, 0.2), (17.0, 0.2)]
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    res = d["res"]
    iy = max(0, min(d["ny"] - 1, int(y_val / res)))
    pts = [(1.0, 0.0)]
    for ix in range(int(1.0 / res), int(17.5 / res)):
        x = ix * res
        z = d["grid"][iy][ix]
        pts.append((x, z))
    pts.append((17.5, 0.0))
    return pts


def render_abcd(
    runs: List[Tuple[str, str, str, List[Dict[str, str]]]],
    out_svg: str,
    title: str,
) -> None:
    W, H = 1180, 820
    p1 = dict(x0=80, y0=60, w=1040, h=315, xmin=1.0, xmax=17.0, ymin=0.0, ymax=3.4)
    t_max = max((float(r["t_s"]) for _, _, _, rows in runs for r in rows), default=60.0)
    p2 = dict(x0=80, y0=450, w=1040, h=305, xmin=0.0, xmax=max(20.0, t_max), ymin=0.0, ymax=3.4)

    def map_pt(p: Dict[str, float], x: float, y: float) -> Tuple[float, float]:
        sx = p["x0"] + (x - p["xmin"]) / (p["xmax"] - p["xmin"]) * p["w"]
        sy = p["y0"] + p["h"] - (y - p["ymin"]) / (p["ymax"] - p["ymin"]) * p["h"]
        return (
            max(p["x0"], min(p["x0"] + p["w"], sx)),
            max(p["y0"], min(p["y0"] + p["h"], sy)),
        )

    lines: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<style>text { font-family: "DejaVu Sans", sans-serif; fill: #1f2937; }</style>',
        f'<text x="80" y="30" font-size="18" font-weight="bold">{title}</text>',
    ]

    def draw_axes(p: Dict[str, float], subtitle: str, xlabel: str, ylabel: str, xticks: List[float], yticks: List[float]) -> None:
        lines.append(f'<text x="{p["x0"]}" y="{p["y0"] - 10}" font-size="13" font-weight="bold">{subtitle}</text>')
        lines.append(
            f'<rect x="{p["x0"]}" y="{p["y0"]}" width="{p["w"]}" height="{p["h"]}" '
            'fill="#f8fafc" stroke="#94a3b8" stroke-width="1"/>'
        )
        for xv in xticks:
            gx, _ = map_pt(p, xv, p["ymin"])
            lines.append(f'<line x1="{gx:.1f}" y1="{p["y0"]}" x2="{gx:.1f}" y2="{p["y0"] + p["h"]}" stroke="#e2e8f0"/>')
            lines.append(f'<text x="{gx:.1f}" y="{p["y0"] + p["h"] + 18}" font-size="11" text-anchor="middle">{xv:g}</text>')
        for yv in yticks:
            _, gy = map_pt(p, p["xmin"], yv)
            lines.append(f'<line x1="{p["x0"]}" y1="{gy:.1f}" x2="{p["x0"] + p["w"]}" y2="{gy:.1f}" stroke="#e2e8f0"/>')
            lines.append(f'<text x="{p["x0"] - 8}" y="{gy + 4:.1f}" font-size="11" text-anchor="end">{yv:.1f}</text>')
        lines.append(f'<text x="{p["x0"] + p["w"] / 2:.1f}" y="{p["y0"] + p["h"] + 38}" font-size="12" text-anchor="middle">{xlabel}</text>')
        lines.append(
            f'<text x="24" y="{p["y0"] + p["h"] / 2:.1f}" font-size="12" text-anchor="middle" '
            f'transform="rotate(-90 24 {p["y0"] + p["h"] / 2:.1f})">{ylabel}</text>'
        )

    draw_axes(
        p1,
        "1. RMUC2025 Side Profile Z_true(x) — Outbound + Target Hover + Return to 1.30 m NW Landing Pad",
        "RMUC2025 Arena X (East, m)",
        "True World Altitude Z (m)",
        [1, 2, 3.5, 5, 7, 9, 11, 13, 15, 17],
        [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0],
    )

    # RMUC2025 terrain silhouette
    terr = [map_pt(p1, x, z) for x, z in load_rmuc_corridor_profile(13.05)]
    lines.append(f'<polygon points="{polyline(terr)}" fill="#cbd5e1" fill-opacity="0.75" stroke="#475569" stroke-width="1.8"/>')

    # Reference nominal cruise Z = 2.30 m and low-alt target Z = 1.20 m
    x_c0, y_c0 = map_pt(p1, 2.0, 2.30)
    x_c1, y_c1 = map_pt(p1, 15.0, 2.30)
    lines.append(f'<line x1="{x_c0:.1f}" y1="{y_c0:.1f}" x2="{x_c1:.1f}" y2="{y_c1:.1f}" stroke="#94a3b8" stroke-width="1.4" stroke-dasharray="4,4"/>')
    lines.append(f'<text x="{x_c1 + 4:.1f}" y="{y_c1 + 4:.1f}" font-size="10" fill="#64748b">Nominal Cruise 2.30m</text>')

    tx, ty = map_pt(p1, 14.8, 1.20)
    lines.append(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="5.5" fill="none" stroke="#0f172a" stroke-width="2"/>')
    lines.append(f'<text x="{tx + 8:.1f}" y="{ty + 4:.1f}" font-size="10.5" font-weight="bold">Target AGL=0.70m (Z=1.20m)</text>')

    for lx, lz, txt in [(2.2, 0.65, "NW Dock 1.30m"), (8.0, 0.35, "Highland 0.8-1.0m"), (14.8, 0.22, "Floor 0.50m")]:
        px, py = map_pt(p1, lx, lz)
        lines.append(f'<text x="{px:.1f}" y="{py:.1f}" font-size="10.5" text-anchor="middle" fill="#334155">{txt}</text>')

    for label, col, dash, rows in runs:
        pts = [map_pt(p1, float(r["truth_x"]), float(r["truth_z_skids"])) for r in rows]
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<polyline points="{polyline(pts)}" fill="none" stroke="{col}" stroke-width="2.4"{da}/>')

    for idx, (label, col, dash, _) in enumerate(runs):
        ly = p1["y0"] + 18 + idx * 18
        lx = p1["x0"] + 16
        da = f' stroke-dasharray="{dash}"' if dash else ""
        lines.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 28}" y2="{ly}" stroke="{col}" stroke-width="2.6"{da}/>')
        lines.append(f'<text x="{lx + 36}" y="{ly + 4}" font-size="11.5">{label}</text>')

    # Panel 2: Time series Z_true(t) across groups (or Z_true vs Z_ekf vs Z_ground for single)
    step_t = max(5.0, round(p2["xmax"] / 10.0 / 5.0) * 5.0)
    t_ticks = [round(i * step_t, 1) for i in range(int(p2["xmax"] / step_t) + 1)]
    if len(runs) == 1:
        label0, _, _, rows0 = runs[0]
        draw_axes(
            p2,
            f"2. Time Series ({label0}): True Z vs EKF Z vs Laser AGL vs Estimated Ground Zg",
            "Time (s)",
            "Height / Distance (m)",
            t_ticks,
            [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0],
        )
        sers = [
            ("truth_z_skids", "#2563eb", "", "UAV True World Z"),
            ("ekf_z_world", "#dc2626", "5,3", "PX4 EKF World Z"),
            ("corr_z_world", "#7c3aed", "3,2", "Corrected World Z (Scheme 2)"),
            ("est_agl_m", "#f59e0b", "", "Laser AGL (compensated)"),
            ("est_ground_z", "#16a34a", "", "Estimated Ground Zg"),
        ]
        for key, col, dash, _ in sers:
            pts = [map_pt(p2, float(r["t_s"]), float(r[key])) for r in rows0]
            da = f' stroke-dasharray="{dash}"' if dash else ""
            lines.append(f'<polyline points="{polyline(pts)}" fill="none" stroke="{col}" stroke-width="2.1"{da}/>')
        for idx, (_, col, dash, lbl) in enumerate(sers):
            ly = p2["y0"] + 18 + idx * 17
            lx = p2["x0"] + 16
            da = f' stroke-dasharray="{dash}"' if dash else ""
            lines.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 26}" y2="{ly}" stroke="{col}" stroke-width="2.3"{da}/>')
            lines.append(f'<text x="{lx + 34}" y="{ly + 4}" font-size="11">{lbl}</text>')
    else:
        draw_axes(
            p2,
            "2. Time Series Comparison: True World Altitude Z_true(t) across Groups A / B / C / D",
            "Time (s)",
            "True World Altitude Z (m)",
            t_ticks,
            [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0],
        )
        for label, col, dash, rows in runs:
            pts = [map_pt(p2, float(r["t_s"]), float(r["truth_z_skids"])) for r in rows]
            da = f' stroke-dasharray="{dash}"' if dash else ""
            lines.append(f'<polyline points="{polyline(pts)}" fill="none" stroke="{col}" stroke-width="2.3"{da}/>')
        for idx, (label, col, dash, _) in enumerate(runs):
            ly = p2["y0"] + 18 + idx * 18
            lx = p2["x0"] + 16
            da = f' stroke-dasharray="{dash}"' if dash else ""
            lines.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 28}" y2="{ly}" stroke="{col}" stroke-width="2.5"{da}/>')
            lines.append(f'<text x="{lx + 36}" y="{ly + 4}" font-size="11.5">{label}</text>')

    lines.append("</svg>")
    os.makedirs(os.path.dirname(out_svg) or ".", exist_ok=True)
    with open(out_svg, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[PLOT] Wrote SVG -> {out_svg}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--single", default="")
    parser.add_argument("--a", default="")
    parser.add_argument("--b", default="")
    parser.add_argument("--c", default="")
    parser.add_argument("--d", default="")
    parser.add_argument("-o", "--out", default="sim_height/logs_rmuc/report.svg")
    args = parser.parse_args()

    runs = []
    if args.single:
        runs.append((os.path.basename(args.single), "#2563eb", "", load_csv(args.single)))
        render_abcd(runs, args.out, f"RMUC2025 NO-GPS Live OpenVINS Flight — {os.path.basename(args.single)}")
    else:
        if args.a:
            runs.append(("Group A: Pure VIO Height (EKF2_HGT_REF=Vision, no laser)", "#f59e0b", "6,3", load_csv(args.a)))
        if args.b:
            runs.append(("Group B: PX4 Hard Range+OF Fusion (EKF2_RNG_CTRL=2, OF=1)", "#dc2626", "8,4", load_csv(args.b)))
        if args.c:
            runs.append(("Group C: Robust Baseline (VIO XY + Baro Z + Onboard Laser)", "#2563eb", "", load_csv(args.c)))
        if args.d:
            runs.append(("Group D: Scheme 2 Joint Terrain-Gated VIO Bias Estimator", "#16a34a", "10,2,2,2", load_csv(args.d)))
        render_abcd(runs, args.out, "RMUC2025 NO-GPS + Live OpenVINS: 4-Group Height Architecture Comparison (A / B / C / D)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
