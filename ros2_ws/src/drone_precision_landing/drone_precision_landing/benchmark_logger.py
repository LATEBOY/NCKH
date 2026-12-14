"""Lightweight buffered benchmark logger for Stage A2 & real-flight telemetry."""

import csv
from datetime import datetime
import json
import os
from typing import Any, Dict, List, Optional
import yaml


class BenchmarkLogger:
    """Buffers 20 Hz control telemetry in RAM and flushes on phase transitions/shutdown."""

    TIMESERIES_FIELDS = [
        "timestamp_sec",
        "state",
        "target_pad_id",
        "marker_scale",
        "drone_x",
        "drone_y",
        "drone_z",
        "err_x",
        "err_y",
        "err_xy",
        "cmd_vx",
        "cmd_vy",
        "cmd_vz",
        "vision_fps",
        "marker_detected",
    ]

    SUMMARY_PAD_FIELDS = [
        "pad_id",
        "lock_time_sec",
        "approach_duration_sec",
        "err_x_final_m",
        "err_y_final_m",
        "err_xy_final_m",
        "z_final_m",
        "marker_loss_count",
        "final_trigger",
        "reason",
        "status",
    ]

    def __init__(
        self,
        enabled: bool,
        base_dir: str,
        config_tag: str,
        config_snapshot: Dict[str, Any],
    ) -> None:
        self.enabled = enabled
        self.run_id = f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{config_tag}"
        self.config_tag = config_tag
        self.run_dir = os.path.join(base_dir, self.run_id) if enabled else ""

        self._ts_buffer: List[List[Any]] = []
        self._pad_summaries: List[Dict[str, Any]] = []
        self._ts_header_written = False
        self._mission_start_iso = datetime.now().isoformat(timespec="seconds")

        if self.enabled:
            os.makedirs(self.run_dir, exist_ok=True)
            self._write_config_snapshot(config_snapshot)

    def _write_config_snapshot(self, config_snapshot: Dict[str, Any]) -> None:
        payload = {
            "run_id": self.run_id,
            "config_tag": self.config_tag,
            "created_at": self._mission_start_iso,
            **config_snapshot,
        }
        path = os.path.join(self.run_dir, "config_snapshot.yaml")
        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump(payload, f, sort_keys=False, allow_unicode=True)

    def record_tick(
        self,
        timestamp_sec: float,
        state: str,
        target_pad_id: int,
        marker_scale: str,
        drone_x: float,
        drone_y: float,
        drone_z: float,
        err_x: Optional[float],
        err_y: Optional[float],
        err_xy: Optional[float],
        cmd_vx: float,
        cmd_vy: float,
        cmd_vz: float,
        vision_fps: float,
        marker_detected: bool,
    ) -> None:
        if not self.enabled:
            return
        self._ts_buffer.append(
            [
                f"{timestamp_sec:.3f}",
                state,
                target_pad_id,
                marker_scale,
                f"{drone_x:.4f}",
                f"{drone_y:.4f}",
                f"{drone_z:.4f}",
                "" if err_x is None else f"{err_x:.4f}",
                "" if err_y is None else f"{err_y:.4f}",
                "" if err_xy is None else f"{err_xy:.4f}",
                f"{cmd_vx:.4f}",
                f"{cmd_vy:.4f}",
                f"{cmd_vz:.4f}",
                f"{vision_fps:.1f}",
                1 if marker_detected else 0,
            ]
        )

    def flush_timeseries(self) -> None:
        if not self.enabled or not self._ts_buffer:
            return
        path = os.path.join(self.run_dir, "timeseries.csv")
        mode = "a" if self._ts_header_written else "w"
        with open(path, mode, newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            if not self._ts_header_written:
                writer.writerow(self.TIMESERIES_FIELDS)
                self._ts_header_written = True
            writer.writerows(self._ts_buffer)
        self._ts_buffer.clear()

    def record_pad_summary(
        self,
        pad_id: int,
        lock_time_sec: Optional[float],
        approach_duration_sec: float,
        err_x_final_m: float,
        err_y_final_m: float,
        err_xy_final_m: float,
        z_final_m: float,
        marker_loss_count: int,
        final_trigger: str,
        reason: str,
        status: str,
    ) -> None:
        if not self.enabled:
            return
        self._pad_summaries.append(
            {
                "pad_id": pad_id,
                "lock_time_sec": None if lock_time_sec is None else round(lock_time_sec, 3),
                "approach_duration_sec": round(approach_duration_sec, 3),
                "err_x_final_m": round(err_x_final_m, 4),
                "err_y_final_m": round(err_y_final_m, 4),
                "err_xy_final_m": round(err_xy_final_m, 4),
                "z_final_m": round(z_final_m, 3),
                "marker_loss_count": int(marker_loss_count),
                "final_trigger": final_trigger,
                "reason": reason,
                "status": status,
            }
        )
        self.flush_timeseries()
        self.write_summaries()

    def write_summaries(self, mission_status: str = "IN_PROGRESS") -> None:
        if not self.enabled:
            return
        csv_path = os.path.join(self.run_dir, "summary_pads.csv")
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=self.SUMMARY_PAD_FIELDS)
            writer.writeheader()
            for row in self._pad_summaries:
                writer.writerow(
                    {k: ("" if row[k] is None else row[k]) for k in self.SUMMARY_PAD_FIELDS}
                )

        errs = [r["err_xy_final_m"] for r in self._pad_summaries]
        n_total = len(self._pad_summaries)
        n_success = sum(1 for r in self._pad_summaries if r["status"] == "SUCCESS")
        n_kpi = sum(1 for e in errs if e < 0.05)

        summary_json = {
            "run_id": self.run_id,
            "config_tag": self.config_tag,
            "started_at": self._mission_start_iso,
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "mission_status": mission_status,
            "pads_completed": n_total,
            "pads_success": n_success,
            "pads_kpi_under_5cm": n_kpi,
            "mean_err_xy_m": round(sum(errs) / n_total, 4) if n_total else None,
            "max_err_xy_m": round(max(errs), 4) if n_total else None,
            "pads": self._pad_summaries,
        }
        json_path = os.path.join(self.run_dir, "summary.json")
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(summary_json, f, indent=2, ensure_ascii=False)

    def close(self, mission_status: str = "FINISHED") -> None:
        if not self.enabled:
            return
        self.flush_timeseries()
        self.write_summaries(mission_status=mission_status)
