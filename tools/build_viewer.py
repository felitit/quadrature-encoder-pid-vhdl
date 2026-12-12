#!/usr/bin/env python3
"""Build docs/simulasyon.html by embedding build/top/tb_top.csv into tools/viewer_template.html."""

from __future__ import annotations

import csv
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
CSV_PATH = ROOT / "build" / "top" / "tb_top.csv"
ALL_CSV_PATH = ROOT / "build" / "top" / "tb_top_all.csv"
TEMPLATE_PATH = ROOT / "tools" / "viewer_template.html"
OUT_PATH = ROOT / "docs" / "simulasyon.html"
PLACEHOLDER = "/*__SIM_DATA__*/null"
SIM_CMD = "bash tools/sim.sh top tb_top sim/top.f"
ALL_SIM_CMD = "bash tools/sim.sh top tb_top_all sim/top_all.f"
SKIP_SCENARIOS = {"7"}
PID_U_SCENARIOS = {"5", "6"}

NUMERIC_COLUMNS = (
    ("t_s", "t"),
    ("pos_ref", "pos_ref"),
    ("vel_ref", "vel_ref"),
    ("acc_ref", "acc_ref"),
    ("pos_meas", "pos_meas"),
    ("vel_meas", "vel_meas"),
    ("acc_meas", "acc_meas"),
    ("plant_pos", "plant_pos"),
    ("plant_vel", "plant_vel"),
    ("u_cmd", "u_cmd"),
)

PID_U_COLUMNS = (
    ("u_pos", "u_pos"),
    ("u_vel", "u_vel"),
    ("u_acc", "u_acc"),
)


def fmt_sig5(raw: str) -> int | float:
    """Parse float string and round to 5 significant digits for compact JSON."""
    val = float(raw)
    if val == 0.0:
        return 0
    rounded = float(f"{val:.5g}")
    if rounded == 0.0:
        return 0
    if rounded.is_integer() and abs(rounded) < 1e15:
        return int(rounded)
    return rounded


def new_scenario_bucket(include_pid_u: bool) -> dict[str, list]:
    """Create empty column lists for one scenario."""
    bucket: dict[str, list] = {"t": [], "mode": []}
    for _, key in NUMERIC_COLUMNS:
        if key not in bucket:
            bucket[key] = []
    if include_pid_u:
        for _, key in PID_U_COLUMNS:
            bucket[key] = []
    return bucket


def load_csv(csv_path: Path, scenarios: dict[str, dict[str, list]]) -> None:
    """Read one simulation CSV and merge scenario columns into scenarios."""
    with csv_path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        if reader.fieldnames is None:
            raise ValueError(f"CSV basligi okunamadi: {csv_path}")
        required = (
            {"scenario", "mode_act"}
            | {col for col, _ in NUMERIC_COLUMNS}
            | {col for col, _ in PID_U_COLUMNS}
        )
        missing = sorted(required - set(reader.fieldnames))
        if missing:
            raise ValueError(f"CSV sutunlari eksik: {', '.join(missing)}")

        for row in reader:
            scen_id = row["scenario"].strip()
            if not scen_id or scen_id in SKIP_SCENARIOS:
                continue
            include_pid_u = scen_id in PID_U_SCENARIOS
            bucket = scenarios.get(scen_id)
            if bucket is None:
                bucket = new_scenario_bucket(include_pid_u)
                scenarios[scen_id] = bucket
            bucket["mode"].append(row["mode_act"].strip())
            for csv_col, json_key in NUMERIC_COLUMNS:
                # Angle drives the A/B strip: keep full CSV resolution (1 count = 0.00024 rev).
                value = float(row[csv_col]) if json_key == "plant_pos" else fmt_sig5(row[csv_col])
                bucket[json_key].append(value)
            if include_pid_u:
                for csv_col, json_key in PID_U_COLUMNS:
                    bucket[json_key].append(fmt_sig5(row[csv_col]))


def main() -> int:
    if not CSV_PATH.is_file():
        print(
            f"Hata: {CSV_PATH} bulunamadi.\n"
            f"Olusturmak icin proje kokunde su komutu calistirin:\n"
            f"  {SIM_CMD}",
            file=sys.stderr,
        )
        return 1

    if not ALL_CSV_PATH.is_file():
        print(
            f"Hata: {ALL_CSV_PATH} bulunamadi.\n"
            f"Olusturmak icin proje kokunde su komutu calistirin:\n"
            f"  {ALL_SIM_CMD}",
            file=sys.stderr,
        )
        return 1

    if not TEMPLATE_PATH.is_file():
        print(f"Hata: sablon bulunamadi: {TEMPLATE_PATH}", file=sys.stderr)
        return 1

    template = TEMPLATE_PATH.read_text(encoding="utf-8")
    if PLACEHOLDER not in template:
        print(
            f"Hata: {TEMPLATE_PATH} icinde '{PLACEHOLDER}' yer tutucusu bulunamadi.",
            file=sys.stderr,
        )
        return 1

    scenarios: dict[str, dict[str, list]] = {}
    try:
        load_csv(CSV_PATH, scenarios)
        load_csv(ALL_CSV_PATH, scenarios)
    except (OSError, ValueError, KeyError) as exc:
        print(f"Hata: CSV okunurken sorun olustu: {exc}", file=sys.stderr)
        return 1

    if not scenarios:
        print(f"Hata: {CSV_PATH} icinde veri satiri yok.", file=sys.stderr)
        return 1

    payload = json.dumps(scenarios, separators=(",", ":"), ensure_ascii=True)
    html = template.replace(PLACEHOLDER, payload, 1)

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(html, encoding="utf-8")

    total_rows = sum(len(s["t"]) for s in scenarios.values())
    size_kb = OUT_PATH.stat().st_size / 1024.0
    print(
        f"Olusturuldu: {OUT_PATH} "
        f"({len(scenarios)} senaryo, {total_rows} satir, {size_kb:.1f} KiB)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
