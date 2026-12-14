#!/usr/bin/env python3
"""Generate benchmark summary tables, 300-DPI plots, Word (.docx) and PDF reports."""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
from typing import Any, Dict, List, Optional, Tuple
import yaml

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np


DEFAULT_BENCHMARK_DIR = Path("/media/lateboy/PHUC/DRONE_NCKH/benchmark_logs")
KPI_THRESHOLD_M = 0.05


@dataclass
class RunData:
    run_dir: Path
    run_id: str
    config_tag: str
    config: Dict[str, Any]
    summary: Dict[str, Any]
    pads: List[Dict[str, Any]]
    timeseries: List[Dict[str, Any]]


def _safe_float(val: Any, default: Optional[float] = None) -> Optional[float]:
    if val is None or val == "":
        return default
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def load_run(run_dir: Path) -> RunData:
    cfg_path = run_dir / "config_snapshot.yaml"
    config = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else {}

    sum_json_path = run_dir / "summary.json"
    summary = json.loads(sum_json_path.read_text(encoding="utf-8")) if sum_json_path.is_file() else {}

    pads: List[Dict[str, Any]] = []
    pads_csv_path = run_dir / "summary_pads.csv"
    if pads_csv_path.is_file():
        with pads_csv_path.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                pads.append(
                    {
                        "pad_id": int(row["pad_id"]),
                        "lock_time_sec": _safe_float(row.get("lock_time_sec")),
                        "approach_duration_sec": _safe_float(row.get("approach_duration_sec"), 0.0),
                        "err_x_final_m": _safe_float(row.get("err_x_final_m"), 0.0),
                        "err_y_final_m": _safe_float(row.get("err_y_final_m"), 0.0),
                        "err_xy_final_m": _safe_float(row.get("err_xy_final_m"), 0.0),
                        "z_final_m": _safe_float(row.get("z_final_m"), 0.0),
                        "marker_loss_count": int(row.get("marker_loss_count") or 0),
                        "final_trigger": row.get("final_trigger", ""),
                        "reason": row.get("reason", ""),
                        "status": row.get("status", "UNKNOWN"),
                    }
                )

    timeseries: List[Dict[str, Any]] = []
    ts_path = run_dir / "timeseries.csv"
    if ts_path.is_file():
        with ts_path.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                timeseries.append(
                    {
                        "t": _safe_float(row.get("timestamp_sec"), 0.0),
                        "state": row.get("state", ""),
                        "target_pad_id": int(row.get("target_pad_id") or -1),
                        "marker_scale": row.get("marker_scale", "none"),
                        "x": _safe_float(row.get("drone_x"), 0.0),
                        "y": _safe_float(row.get("drone_y"), 0.0),
                        "z": _safe_float(row.get("drone_z"), 0.0),
                        "err_x": _safe_float(row.get("err_x")),
                        "err_y": _safe_float(row.get("err_y")),
                        "err_xy": _safe_float(row.get("err_xy")),
                        "vision_fps": _safe_float(row.get("vision_fps"), 0.0),
                        "marker_detected": int(row.get("marker_detected") or 0),
                    }
                )

    run_id = str(config.get("run_id") or summary.get("run_id") or run_dir.name)
    config_tag = str(config.get("config_tag") or summary.get("config_tag") or "default")
    return RunData(
        run_dir=run_dir,
        run_id=run_id,
        config_tag=config_tag,
        config=config,
        summary=summary,
        pads=pads,
        timeseries=timeseries,
    )


def _stats(values: List[float]) -> Tuple[float, float, float, float]:
    if not values:
        return (0.0, 0.0, 0.0, 0.0)
    arr = np.array(values, dtype=float)
    std = float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0
    return (float(np.mean(arr)), std, float(np.min(arr)), float(np.max(arr)))


def compute_summary_rows(runs: List[RunData]) -> List[Dict[str, Any]]:
    by_pad: Dict[int, List[Dict[str, Any]]] = {}
    for r in runs:
        for p in r.pads:
            by_pad.setdefault(p["pad_id"], []).append(p)

    rows: List[Dict[str, Any]] = []
    all_pads: List[Dict[str, Any]] = []
    for pid in sorted(by_pad.keys()):
        plist = by_pad[pid]
        all_pads.extend(plist)
        rows.append(_summarize_group(f"Pad {pid}", plist))
    if all_pads:
        rows.append(_summarize_group("OVERALL", all_pads))
    return rows


def _summarize_group(label: str, plist: List[Dict[str, Any]]) -> Dict[str, Any]:
    errs = [p["err_xy_final_m"] for p in plist]
    zs = [p["z_final_m"] for p in plist]
    durs = [p["approach_duration_sec"] for p in plist]
    succ = sum(1 for p in plist if p["status"] == "SUCCESS")
    mean_e, std_e, min_e, max_e = _stats(errs)
    mean_z, _, _, _ = _stats(zs)
    mean_d, _, _, _ = _stats(durs)
    kpi_ok = mean_e < KPI_THRESHOLD_M and max_e < KPI_THRESHOLD_M
    return {
        "group": label,
        "count": len(plist),
        "success_rate_pct": round(100.0 * succ / len(plist), 1),
        "err_mean_m": round(mean_e, 4),
        "err_std_m": round(std_e, 4),
        "err_min_m": round(min_e, 4),
        "err_max_m": round(max_e, 4),
        "z_mean_m": round(mean_z, 3),
        "dur_mean_s": round(mean_d, 2),
        "kpi_pass": "DAT (< 0.05 m)" if kpi_ok else "CHUA DAT (>= 0.05 m)",
    }


def write_summary_tables(rows: List[Dict[str, Any]], out_dir: Path) -> None:
    csv_path = out_dir / "benchmark_summary_table.csv"
    if rows:
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    md_lines = [
        "# Bang tong hop so lieu Benchmark (Giai doan A2)",
        "",
        "| Nhom | So luot | Ty le thanh cong (%) | Mean err_xy (m) | Std (m) | Min (m) | Max (m) | Mean Z (m) | Mean Dur (s) | KPI (< 0.05 m) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for r in rows:
        md_lines.append(
            f"| {r['group']} | {r['count']} | {r['success_rate_pct']:.1f} | "
            f"{r['err_mean_m']:.4f} | {r['err_std_m']:.4f} | {r['err_min_m']:.4f} | {r['err_max_m']:.4f} | "
            f"{r['z_mean_m']:.3f} | {r['dur_mean_s']:.2f} | {r['kpi_pass']} |"
        )
    (out_dir / "benchmark_summary_table.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")


def generate_plots(runs: List[RunData], plots_dir: Path) -> Dict[str, Path]:
    plots_dir.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    paths: Dict[str, Path] = {}

    # 1. landing_scatter_2d.png
    fig, ax = plt.subplots(figsize=(6.5, 6.2), dpi=300)
    colors = {1: "#1f77b4", 2: "#2ca02c", 3: "#ff7f0e", 4: "#9467bd"}
    max_lim = 0.18
    for r in runs:
        for p in r.pads:
            pid = p["pad_id"]
            ex, ey = p["err_x_final_m"], p["err_y_final_m"]
            max_lim = max(max_lim, abs(ex) + 0.03, abs(ey) + 0.03)
            ax.scatter(
                ex, ey,
                c=colors.get(pid, "#333333"),
                s=70, alpha=0.85, edgecolors="k", linewidths=0.6,
                label=f"Pad {pid}",
            )
    ax.add_patch(Circle((0, 0), 0.05, fill=False, edgecolor="red", linestyle="--", linewidth=1.6, label="KPI 0.05 m (5 cm)"))
    ax.add_patch(Circle((0, 0), 0.15, fill=False, edgecolor="gray", linestyle=":", linewidth=1.3, label="Vong 0.15 m (15 cm)"))
    ax.axhline(0, color="k", linewidth=0.7, alpha=0.5)
    ax.axvline(0, color="k", linewidth=0.7, alpha=0.5)
    ax.set_xlim(-max_lim, max_lim)
    ax.set_ylim(-max_lim, max_lim)
    ax.set_aspect("equal")
    ax.set_xlabel("Sai số trục X / North (m)")
    ax.set_ylabel("Sai số trục Y / East (m)")
    ax.set_title("Phân tán điểm chạm đất quanh tâm bãi đáp (0, 0)")
    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    ax.legend(by_label.values(), by_label.keys(), loc="upper right", fontsize=8.5)
    p1 = plots_dir / "landing_scatter_2d.png"
    fig.tight_layout()
    fig.savefig(p1, dpi=300)
    plt.close(fig)
    paths["scatter"] = p1

    # 2. pad_error_comparison.png
    fig, ax = plt.subplots(figsize=(7.5, 4.8), dpi=300)
    tags = list(dict.fromkeys(r.config_tag for r in runs))
    pad_ids = sorted({p["pad_id"] for r in runs for p in r.pads}) or [1, 2, 3, 4]
    x = np.arange(len(pad_ids))
    width = 0.72 / max(len(tags), 1)
    for idx, tag in enumerate(tags):
        means, stds = [], []
        for pid in pad_ids:
            vals = [p["err_xy_final_m"] for r in runs if r.config_tag == tag for p in r.pads if p["pad_id"] == pid]
            m, s, _, _ = _stats(vals)
            means.append(m)
            stds.append(s)
        offset = (idx - (len(tags) - 1) / 2.0) * width
        bars = ax.bar(
            x + offset, means, width,
            yerr=stds if any(s > 0 for s in stds) else None,
            capsize=4, label=tag, alpha=0.88, edgecolor="k", linewidth=0.6,
        )
        for b, m in zip(bars, means):
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.004, f"{m:.3f}", ha="center", va="bottom", fontsize=8)
    ax.axhline(KPI_THRESHOLD_M, color="red", linestyle="--", linewidth=1.5, label="Ngưỡng KPI 0.05 m")
    ax.set_xticks(x)
    ax.set_xticklabels([f"Pad {pid}" for pid in pad_ids])
    ax.set_ylabel("Sai số ngang err_xy (m)")
    ax.set_title("So sánh sai số hạ cánh theo từng bãi đáp (ID 1–4)")
    ax.legend(loc="upper right", fontsize=8.5)
    p2 = plots_dir / "pad_error_comparison.png"
    fig.tight_layout()
    fig.savefig(p2, dpi=300)
    plt.close(fig)
    paths["bar"] = p2

    # 3. altitude_and_xy_error_profile.png (from primary/latest run)
    primary = runs[-1]
    fig, ax1 = plt.subplots(figsize=(8.0, 4.8), dpi=300)
    va_rows = [row for row in primary.timeseries if row["state"] == "VISUAL_APPROACH" and row["err_xy"] is not None]
    if va_rows:
        t0 = va_rows[0]["t"]
        ts = [r["t"] - t0 for r in va_rows]
        zs = [abs(r["z"]) for r in va_rows]
        es = [r["err_xy"] for r in va_rows]
        scales = [r["marker_scale"] for r in va_rows]

        ax1.plot(ts, zs, color="#1f77b4", linewidth=1.6, label="Độ cao |z| (m)")
        ax1.set_xlabel("Thời gian pha VISUAL_APPROACH (s)")
        ax1.set_ylabel("Độ cao |z| (m)", color="#1f77b4")
        ax1.tick_params(axis="y", labelcolor="#1f77b4")

        ax2 = ax1.twinx()
        ax2.plot(ts, es, color="#d62728", linewidth=1.4, alpha=0.85, label="Sai số ngang err_xy (m)")
        ax2.axhline(KPI_THRESHOLD_M, color="red", linestyle="--", linewidth=1.1, alpha=0.7, label="Ngưỡng 0.05 m")
        ax2.set_ylabel("Sai số ngang err_xy (m)", color="#d62728")
        ax2.tick_params(axis="y", labelcolor="#d62728")

        labeled_switch = False
        for i in range(1, len(scales)):
            if scales[i - 1] == "large" and scales[i] == "small":
                ax1.axvline(
                    ts[i], color="green", linestyle="-.", linewidth=1.2,
                    label="Chuyển large -> small" if not labeled_switch else None,
                )
                labeled_switch = True
        lines1, labels1 = ax1.get_legend_handles_labels()
        lines2, labels2 = ax2.get_legend_handles_labels()
        ax1.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=8)
    else:
        ax1.text(0.5, 0.5, "Chưa có dữ liệu VISUAL_APPROACH", ha="center", va="center", transform=ax1.transAxes)
    ax1.set_title(f"Diễn biến độ cao z(t) & sai số err_xy(t) — {primary.run_id}")
    p3 = plots_dir / "altitude_and_xy_error_profile.png"
    fig.tight_layout()
    fig.savefig(p3, dpi=300)
    plt.close(fig)
    paths["profile"] = p3

    # 4. trajectory_xy_topdown.png
    fig, ax = plt.subplots(figsize=(6.8, 6.2), dpi=300)
    if primary.timeseries:
        xs = [r["x"] for r in primary.timeseries]
        ys = [r["y"] for r in primary.timeseries]
        ax.plot(ys, xs, color="#1f77b4", linewidth=1.3, alpha=0.85, label="Quỹ đạo bay (NED)")
        ax.scatter([ys[0]], [xs[0]], color="green", s=80, marker="^", zorder=5, label="Điểm xuất phát")
        for pid in sorted({p["pad_id"] for p in primary.pads}):
            p_rows = [r for r in primary.timeseries if r["target_pad_id"] == pid and r["state"] == "VISUAL_APPROACH"]
            if p_rows:
                ax.scatter([p_rows[-1]["y"]], [p_rows[-1]["x"]], color="red", s=75, marker="x", linewidths=2, zorder=6)
                ax.annotate(f"Pad {pid}", (p_rows[-1]["y"], p_rows[-1]["x"]), xytext=(5, 5), textcoords="offset points", fontsize=8.5, fontweight="bold")
    ax.set_xlabel("East Y (m)")
    ax.set_ylabel("North X (m)")
    ax.set_title(f"Quỹ đạo bay 2D Top-Down — {primary.run_id}")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(loc="best", fontsize=8.5)
    p4 = plots_dir / "trajectory_xy_topdown.png"
    fig.tight_layout()
    fig.savefig(p4, dpi=300)
    plt.close(fig)
    paths["traj"] = p4

    return paths


def _auto_commentary(runs: List[RunData], summary_rows: List[Dict[str, Any]]) -> List[str]:
    all_pads = [p for r in runs for p in r.pads]
    if not all_pads:
        return ["Chưa có dữ liệu hạ cánh để nhận xét tự động."]
    worst = max(all_pads, key=lambda p: p["err_xy_final_m"])
    total_losses = sum(p["marker_loss_count"] for p in all_pads)
    overall = next((r for r in summary_rows if r["group"] == "OVERALL"), None)
    notes = [
        f"• Bãi đáp có sai số lớn nhất: Pad {worst['pad_id']} (err_xy = {worst['err_xy_final_m']:.4f} m, z_final = {worst['z_final_m']:.3f} m, lý do: {worst['reason']}).",
        f"• Tổng số lần mất dấu marker trong pha tiếp cận: {total_losses} lần trên {len(all_pads)} lượt hạ cánh.",
    ]
    if overall:
        if overall["err_max_m"] < KPI_THRESHOLD_M:
            notes.append(f"• Đánh giá KPI (< 0.05 m): ĐẠT (Mean = {overall['err_mean_m']:.4f} m, Max = {overall['err_max_m']:.4f} m).")
        else:
            notes.append(
                f"• Đánh giá KPI (< 0.05 m): CHƯA ĐẠT (Mean = {overall['err_mean_m']:.4f} m, Max = {overall['err_max_m']:.4f} m). "
                "Đề xuất: giảm descent_speed_near_mps xuống 0.10 m/s, tăng nhẹ kd_xy hoặc hạ touchdown_altitude_m để ổn định tâm trước khi handoff."
            )
    return notes


def _build_param_rows(config: Dict[str, Any]) -> List[Tuple[str, str]]:
    msm = config.get("mission_state_machine", {})
    vis = config.get("vision_node", {})
    keys = [
        ("Môi trường", config.get("environment", "sitl")),
        ("kp_xy / ki_xy / kd_xy", f"{msm.get('kp_xy', '-')}/{msm.get('ki_xy', '-')}/{msm.get('kd_xy', '-')}"),
        ("max_horiz_vel_mps", str(msm.get("max_horiz_vel_mps", "-"))),
        ("descent_speed_far / near (m/s)", f"{msm.get('descent_speed_far_mps', '-')} / {msm.get('descent_speed_near_mps', '-')}"),
        ("touchdown_altitude_m", str(msm.get("touchdown_altitude_m", "-"))),
        ("align_tolerance_final_m", str(msm.get("align_tolerance_final_m", "-"))),
        ("landing_mode", str(msm.get("landing_mode", "-"))),
        ("EMA alt / alpha", f"{vis.get('ema_altitude_threshold_m', '-')} m / {vis.get('ema_alpha_low_alt', '-')}"),
        ("CLAHE / Pyramid", f"{vis.get('enable_clahe', '-')} / {vis.get('enable_pyramid', '-')}"),
    ]
    return keys


def export_docx(
    runs: List[RunData],
    summary_rows: List[Dict[str, Any]],
    plots: Dict[str, Path],
    out_docx: Path,
) -> None:
    from docx import Document
    from docx.shared import Inches, Pt

    primary = runs[-1]
    doc = Document()
    style = doc.styles["Normal"]
    style.font.name = "DejaVu Sans"
    style.font.size = Pt(10)

    doc.add_heading("BÁO CÁO DỮ LIỆU KỸ THUẬT BENCHMARK (GIAI ĐOẠN A2)", level=0)
    doc.add_paragraph(
        f"Đợt thử nghiệm: {primary.config_tag} | Run ID: {primary.run_id} | "
        f"Thời gian tạo: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')} | "
        f"Số lượt phân tích: {len(runs)}"
    )

    doc.add_heading("1. Thông số cấu hình hệ thống", level=1)
    param_rows = _build_param_rows(primary.config)
    t_cfg = doc.add_table(rows=1, cols=2)
    t_cfg.style = "Table Grid"
    t_cfg.rows[0].cells[0].text = "Tham số"
    t_cfg.rows[0].cells[1].text = "Giá trị"
    for k, v in param_rows:
        row = t_cfg.add_row().cells
        row[0].text = k
        row[1].text = v

    doc.add_heading("2. Kết quả chi tiết từng bãi đáp", level=1)
    pad_headers = ["Run ID", "Pad", "Lock (s)", "Dur (s)", "err_xy (m)", "z_final (m)", "Mất dấu", "Trigger", "Trạng thái"]
    t_pad = doc.add_table(rows=1, cols=len(pad_headers))
    t_pad.style = "Table Grid"
    for i, h in enumerate(pad_headers):
        t_pad.rows[0].cells[i].text = h
    for r in runs:
        for p in r.pads:
            row = t_pad.add_row().cells
            vals = [
                r.run_id[:15],
                str(p["pad_id"]),
                "-" if p["lock_time_sec"] is None else f"{p['lock_time_sec']:.2f}",
                f"{p['approach_duration_sec']:.2f}",
                f"{p['err_xy_final_m']:.4f}",
                f"{p['z_final_m']:.3f}",
                str(p["marker_loss_count"]),
                p["final_trigger"],
                p["status"],
            ]
            for i, val in enumerate(vals):
                row[i].text = val

    doc.add_heading("3. Bảng thống kê Mean / Std / Min / Max & Đánh giá KPI (< 0.05 m)", level=1)
    sum_headers = ["Nhóm", "Số lượt", "Thành công (%)", "Mean (m)", "Std (m)", "Min (m)", "Max (m)", "Mean Z (m)", "KPI"]
    t_sum = doc.add_table(rows=1, cols=len(sum_headers))
    t_sum.style = "Table Grid"
    for i, h in enumerate(sum_headers):
        t_sum.rows[0].cells[i].text = h
    for r in summary_rows:
        row = t_sum.add_row().cells
        vals = [
            r["group"],
            str(r["count"]),
            f"{r['success_rate_pct']:.1f}",
            f"{r['err_mean_m']:.4f}",
            f"{r['err_std_m']:.4f}",
            f"{r['err_min_m']:.4f}",
            f"{r['err_max_m']:.4f}",
            f"{r['z_mean_m']:.3f}",
            r["kpi_pass"],
        ]
        for i, val in enumerate(vals):
            row[i].text = val

    doc.add_heading("4. Nhận xét kỹ thuật tự động", level=1)
    for note in _auto_commentary(runs, summary_rows):
        doc.add_paragraph(note)

    doc.add_heading("5. Biểu đồ phân tích", level=1)
    captions = [
        ("scatter", "Hình 1: Phân tán điểm chạm đất (err_x, err_y) quanh tâm bãi đáp (0, 0)."),
        ("bar", "Hình 2: So sánh sai số ngang err_xy giữa các bãi đáp ID 1–4 với ngưỡng KPI 0.05 m."),
        ("profile", "Hình 3: Diễn biến độ cao z(t), sai số err_xy(t) và thời điểm chuyển marker large -> small."),
        ("traj", "Hình 4: Quỹ đạo bay 2D Top-Down từ GRID_SEARCH qua 4 bãi đáp."),
    ]
    for key, cap in captions:
        if key in plots and plots[key].is_file():
            doc.add_picture(str(plots[key]), width=Inches(6.0))
            doc.add_paragraph(cap)

    doc.save(str(out_docx))


def export_pdf(
    out_docx: Path,
    out_pdf: Path,
    runs: List[RunData],
    summary_rows: List[Dict[str, Any]],
    plots: Dict[str, Path],
) -> str:
    soffice = shutil.which("soffice") or shutil.which("libreoffice")
    if soffice:
        res = subprocess.run(
            [soffice, "--headless", "--convert-to", "pdf", "--outdir", str(out_pdf.parent), str(out_docx)],
            capture_output=True,
            text=True,
        )
        converted = out_docx.with_suffix(".pdf")
        if res.returncode == 0 and converted.is_file():
            if converted != out_pdf:
                converted.rename(out_pdf)
            return "libreoffice"

    # Fallback: ReportLab with DejaVuSans for full Vietnamese Unicode support
    from reportlab.lib import colors
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
    from reportlab.lib.units import cm
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.platypus import Image, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

    font_reg = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    font_bold = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
    pdfmetrics.registerFont(TTFont("DejaVuSans", font_reg))
    pdfmetrics.registerFont(TTFont("DejaVuSans-Bold", font_bold))

    styles = getSampleStyleSheet()
    s_title = ParagraphStyle("VNTitle", parent=styles["Title"], fontName="DejaVuSans-Bold", fontSize=15, spaceAfter=8)
    s_h1 = ParagraphStyle("VNH1", parent=styles["Heading2"], fontName="DejaVuSans-Bold", fontSize=11.5, spaceBefore=10, spaceAfter=4)
    s_body = ParagraphStyle("VNBody", parent=styles["Normal"], fontName="DejaVuSans", fontSize=9.2, leading=13)

    primary = runs[-1]
    story: List[Any] = [
        Paragraph("BÁO CÁO DỮ LIỆU KỸ THUẬT BENCHMARK (GIAI ĐOẠN A2)", s_title),
        Paragraph(
            f"Đợt thử nghiệm: <b>{primary.config_tag}</b> | Run ID: <b>{primary.run_id}</b> | "
            f"Ngày xuất: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
            s_body,
        ),
        Spacer(1, 0.3 * cm),
        Paragraph("1. Thông số cấu hình hệ thống", s_h1),
    ]

    def _make_table(data: List[List[str]], col_widths=None) -> Table:
        t = Table(data, colWidths=col_widths)
        t.setStyle(
            TableStyle(
                [
                    ("FONTNAME", (0, 0), (-1, 0), "DejaVuSans-Bold"),
                    ("FONTNAME", (0, 1), (-1, -1), "DejaVuSans"),
                    ("FONTSIZE", (0, 0), (-1, -1), 8),
                    ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#E8EEF5")),
                    ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
                    ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                    ("LEFTPADDING", (0, 0), (-1, -1), 4),
                    ("RIGHTPADDING", (0, 0), (-1, -1), 4),
                ]
            )
        )
        return t

    cfg_table = [["Tham số", "Giá trị"]] + [[k, v] for k, v in _build_param_rows(primary.config)]
    story.append(_make_table(cfg_table, col_widths=[6.5 * cm, 10.5 * cm]))

    story.append(Paragraph("2. Kết quả chi tiết từng bãi đáp", s_h1))
    pad_data = [["Pad", "Lock(s)", "Dur(s)", "err_xy(m)", "z_final(m)", "Mất dấu", "Trigger", "Trạng thái"]]
    for r in runs:
        for p in r.pads:
            pad_data.append(
                [
                    str(p["pad_id"]),
                    "-" if p["lock_time_sec"] is None else f"{p['lock_time_sec']:.2f}",
                    f"{p['approach_duration_sec']:.2f}",
                    f"{p['err_xy_final_m']:.4f}",
                    f"{p['z_final_m']:.3f}",
                    str(p["marker_loss_count"]),
                    p["final_trigger"],
                    p["status"],
                ]
            )
    story.append(_make_table(pad_data))

    story.append(Paragraph("3. Bảng thống kê Mean / Std / Min / Max & Đánh giá KPI", s_h1))
    sum_data = [["Nhóm", "Lượt", "TC(%)", "Mean(m)", "Std(m)", "Min(m)", "Max(m)", "KPI (<0.05m)"]]
    for r in summary_rows:
        sum_data.append(
            [
                r["group"],
                str(r["count"]),
                f"{r['success_rate_pct']:.1f}",
                f"{r['err_mean_m']:.4f}",
                f"{r['err_std_m']:.4f}",
                f"{r['err_min_m']:.4f}",
                f"{r['err_max_m']:.4f}",
                r["kpi_pass"],
            ]
        )
    story.append(_make_table(sum_data))

    story.append(Paragraph("4. Nhận xét kỹ thuật tự động", s_h1))
    for note in _auto_commentary(runs, summary_rows):
        story.append(Paragraph(note, s_body))

    story.append(Paragraph("5. Biểu đồ phân tích", s_h1))
    captions = [
        ("scatter", "Hình 1: Phân tán điểm chạm đất (err_x, err_y) quanh tâm bãi đáp (0, 0)."),
        ("bar", "Hình 2: So sánh sai số ngang err_xy giữa các bãi đáp ID 1–4."),
        ("profile", "Hình 3: Diễn biến độ cao z(t) & sai số err_xy(t) trong pha hạ cánh."),
        ("traj", "Hình 4: Quỹ đạo bay 2D Top-Down qua 4 bãi đáp."),
    ]
    for key, cap in captions:
        if key in plots and plots[key].is_file():
            story.append(Spacer(1, 0.2 * cm))
            story.append(Image(str(plots[key]), width=14.5 * cm, height=10.0 * cm, kind="proportional"))
            story.append(Paragraph(cap, s_body))

    doc = SimpleDocTemplate(str(out_pdf), pagesize=A4, leftMargin=1.8 * cm, rightMargin=1.8 * cm, topMargin=1.5 * cm, bottomMargin=1.5 * cm)
    doc.build(story)
    return "reportlab"


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Stage A2 benchmark plots, Word and PDF reports.")
    parser.add_argument("--runs", nargs="+", type=Path, help="One or more benchmark_logs/<run_id> directories")
    parser.add_argument("--latest", action="store_true", help="Use latest run in benchmark_logs/")
    parser.add_argument("--output", type=Path, default=None, help="Output directory (defaults to single run dir)")
    args = parser.parse_args()

    run_dirs: List[Path] = []
    if args.runs:
        run_dirs = [p.resolve() for p in args.runs]
    elif args.latest or DEFAULT_BENCHMARK_DIR.is_dir():
        candidates = sorted([d for d in DEFAULT_BENCHMARK_DIR.iterdir() if d.is_dir()]) if DEFAULT_BENCHMARK_DIR.is_dir() else []
        if candidates:
            run_dirs = [candidates[-1]]

    if not run_dirs:
        print("[ERROR] No benchmark run directories found. Provide --runs <dir>.")
        return

    runs = [load_run(d) for d in run_dirs]
    primary = runs[-1]
    out_dir = args.output.resolve() if args.output else (primary.run_dir if len(runs) == 1 else DEFAULT_BENCHMARK_DIR / f"compare_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
    out_dir.mkdir(parents=True, exist_ok=True)

    summary_rows = compute_summary_rows(runs)
    write_summary_tables(summary_rows, out_dir)
    plots = generate_plots(runs, out_dir / "plots")

    base_name = f"Dữ liệu kỹ thuật - {primary.config_tag}_{primary.run_id}"
    out_docx = out_dir / f"{base_name}.docx"
    out_pdf = out_dir / f"{base_name}.pdf"
    export_docx(runs, summary_rows, plots, out_docx)
    pdf_backend = export_pdf(out_docx, out_pdf, runs, summary_rows, plots)

    print(f"[OK] Summary tables -> {out_dir / 'benchmark_summary_table.md'}")
    print(f"[OK] 4 Plots (300 DPI) -> {out_dir / 'plots'}")
    print(f"[OK] Word -> {out_docx}")
    print(f"[OK] PDF ({pdf_backend}) -> {out_pdf}")


if __name__ == "__main__":
    main()
