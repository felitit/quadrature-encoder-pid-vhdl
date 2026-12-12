"""Plot closed-loop simulation CSV and encoder VCD results into docs/assets."""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.axes import Axes
from matplotlib.figure import Figure

# Okabe-Ito colorblind-friendly palette
C_BLUE = "#0072B2"
C_ORANGE = "#D55E00"
C_GREEN = "#009E73"
C_SKY = "#56B4E9"
C_AMBER = "#E69F00"
C_PURPLE = "#CC79A7"
C_BLACK = "#222222"
C_GRAY = "#888888"

NUMERIC_COLS = (
    "t_s",
    "pos_ref",
    "vel_ref",
    "acc_ref",
    "pos_meas",
    "vel_meas",
    "acc_meas",
    "plant_pos",
    "plant_vel",
    "u_cmd",
    "u_pos",
    "u_vel",
    "u_acc",
)

TIME_UNITS_US = {
    "s": 1e6,
    "ms": 1e3,
    "us": 1.0,
    "ns": 1e-3,
    "ps": 1e-6,
    "fs": 1e-9,
}

MODE_STYLES = {
    "10": (C_SKY, "mod 10: hız PID"),
    "01": (C_GREEN, "mod 01: konum PID"),
    "00": (C_GRAY, "mod 00: motor kapalı"),
    "11": (C_PURPLE, "mod 11: ivme PID"),
}


def _configure_matplotlib() -> None:
    """Apply consistent font, line width, and colorblind-friendly cycle."""
    plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
    plt.rcParams["lines.linewidth"] = 1.2
    try:
        from cycler import cycler

        plt.rcParams["axes.prop_cycle"] = cycler(
            color=[C_BLUE, C_ORANGE, C_GREEN, C_SKY, C_AMBER, C_PURPLE]
        )
    except ImportError:
        pass


def _save_figure(fig: Figure, out_path: Path) -> Path:
    """Finalize layout, save PNG at 150 DPI, close figure, and log path."""
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"yazildi: {out_path}")
    return out_path


def read_csv_by_scenario(csv_path: Path) -> dict[int, dict[str, list]]:
    """Read tb_top.csv grouped by scenario ID using csv.DictReader."""
    scenarios: dict[int, dict[str, list]] = {}
    with csv_path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            scen = int(row["scenario"])
            if scen not in scenarios:
                scenarios[scen] = {"mode_act": [], **{c: [] for c in NUMERIC_COLS}}
            bucket = scenarios[scen]
            bucket["mode_act"].append(row["mode_act"].strip())
            for col in NUMERIC_COLS:
                bucket[col].append(float(row[col]))
    return scenarios


def _timescale_to_us(text: str) -> float:
    """Convert a VCD $timescale string (e.g. '1fs', '10 ns') to microseconds."""
    cleaned = "".join(text.split()).lower()
    idx = 0
    while idx < len(cleaned) and cleaned[idx].isdigit():
        idx += 1
    mag = int(cleaned[:idx]) if idx > 0 else 1
    unit = cleaned[idx:]
    return mag * TIME_UNITS_US.get(unit, 1e-9)


def _parse_vcd_header(
    fh,
    target_scope: str,
    target_names: tuple[str, ...],
) -> tuple[float, dict[str, str]]:
    """Parse VCD header; collect first $var IDs in target top scope only."""
    tick_us = 1e-9
    scope_stack: list[str] = []
    name_to_id: dict[str, str] = {}
    left_target = False
    cmd: list[str] = []

    for line in fh:
        for tok in line.split():
            cmd.append(tok)
            if tok != "$end":
                continue
            kw = cmd[0]
            if kw == "$timescale":
                tick_us = _timescale_to_us(" ".join(cmd[1:-1]))
            elif kw == "$scope" and len(cmd) >= 3:
                scope_stack.append(cmd[-2])
            elif kw == "$upscope" and scope_stack:
                if scope_stack == [target_scope]:
                    left_target = True
                scope_stack.pop()
            elif kw == "$var" and len(cmd) >= 6:
                if not left_target and scope_stack == [target_scope]:
                    sig_name = cmd[4].split("[")[0]
                    if sig_name in target_names and sig_name not in name_to_id:
                        name_to_id[sig_name] = cmd[3]
            elif kw == "$enddefinitions":
                return tick_us, {v: k for k, v in name_to_id.items()}
            cmd.clear()
    return tick_us, {v: k for k, v in name_to_id.items()}


def _parse_signed32(bits: str) -> int:
    """Parse 32-bit two's complement binary string; treat x/z/u as 0."""
    low = bits.lower()
    if not low or any(ch not in "01" for ch in low):
        return 0
    val = int(low, 2)
    if len(low) == 32 and low[0] == "1":
        val -= 1 << 32
    return val


def read_vcd_signals(
    vcd_path: Path,
    target_scope: str = "tb_encoder",
    target_names: tuple[str, ...] = ("a_in", "b_in", "pos_cnt"),
) -> tuple[dict[str, tuple[list[float], list[int]]], float]:
    """Stream VCD value changes for target signals in target_scope."""
    series: dict[str, tuple[list[float], list[int]]] = {
        name: ([], []) for name in target_names
    }
    cur_t_us = 0.0
    with vcd_path.open("r", encoding="utf-8", errors="replace") as fh:
        tick_us, id_to_name = _parse_vcd_header(fh, target_scope, target_names)
        if not id_to_name:
            return series, 0.0
        for raw in fh:
            line = raw.strip()
            if not line or line[0] == "$":
                continue
            if line[0] == "#":
                cur_t_us = int(line[1:]) * tick_us
            elif line[0] in ("b", "B"):
                parts = line.split()
                if len(parts) >= 2 and parts[1] in id_to_name:
                    t_list, v_list = series[id_to_name[parts[1]]]
                    t_list.append(cur_t_us)
                    v_list.append(_parse_signed32(parts[0][1:]))
            elif line[0] in ("r", "R"):
                continue
            else:
                id_code = line[1:].strip()
                if id_code in id_to_name:
                    t_list, v_list = series[id_to_name[id_code]]
                    t_list.append(cur_t_us)
                    v_list.append(1 if line[0] in ("1", "h", "H") else 0)
    return series, cur_t_us


def _plot_two_panel(
    t_s: list[float],
    top_series: list[tuple[list[float], str, str, str, float]],
    u_cmd: list[float],
    title: str,
    y_label_top: str,
    out_path: Path,
) -> Path:
    """Create a standard 2-row response + u_cmd subplot figure."""
    fig, (ax_top, ax_bot) = plt.subplots(2, 1, sharex=True, figsize=(9, 6), dpi=150)
    for vals, label, color, style, width in top_series:
        ax_top.plot(t_s, vals, label=label, color=color, linestyle=style, linewidth=width)
    ax_top.set_title(title)
    ax_top.set_ylabel(y_label_top)
    ax_top.grid(True, alpha=0.3)
    ax_top.legend(loc="best", fontsize=9)

    ax_bot.plot(t_s, u_cmd, label="u_cmd", color=C_BLUE, linewidth=1.2)
    ax_bot.set_ylabel("Motor komutu u_cmd [-]")
    ax_bot.set_xlabel("Zaman [s]")
    ax_bot.set_ylim(-1.1, 1.1)
    ax_bot.grid(True, alpha=0.3)
    ax_bot.legend(loc="best", fontsize=9)
    return _save_figure(fig, out_path)


def plot_t1(data: dict[str, list], out_dir: Path) -> Path:
    """Plot T1 position step response."""
    top_series = [
        (data["pos_ref"], "pos_ref (referans)", C_ORANGE, "--", 1.2),
        (data["pos_meas"], "pos_meas (kestirim)", C_BLUE, "-", 1.2),
        (data["plant_pos"], "plant_pos (gerçek)", C_GREEN, "-", 0.85),
    ]
    return _plot_two_panel(
        data["t_s"],
        top_series,
        data["u_cmd"],
        "T1: Konum Adımı Yanıtı",
        "Konum [tur]",
        out_dir / "t1_konum.png",
    )


def plot_t2(data: dict[str, list], out_dir: Path) -> Path:
    """Plot T2 velocity step response."""
    top_series = [
        (data["vel_ref"], "vel_ref (referans)", C_ORANGE, "--", 1.2),
        (data["vel_meas"], "vel_meas (kestirim)", C_BLUE, "-", 1.2),
        (data["plant_vel"], "plant_vel (gerçek)", C_GREEN, "-", 0.85),
    ]
    return _plot_two_panel(
        data["t_s"],
        top_series,
        data["u_cmd"],
        "T2: Hız Adımı Yanıtı",
        "Hız [tur/s]",
        out_dir / "t2_hiz.png",
    )


def plot_t3(data: dict[str, list], out_dir: Path) -> Path:
    """Plot T3 acceleration tracking response."""
    top_series = [
        (data["acc_ref"], "acc_ref (referans)", C_ORANGE, "--", 1.2),
        (data["acc_meas"], "acc_meas (kestirim)", C_BLUE, "-", 1.2),
    ]
    return _plot_two_panel(
        data["t_s"],
        top_series,
        data["u_cmd"],
        "T3: İvme İzleme Yanıtı",
        "İvme [tur/s²]",
        out_dir / "t3_ivme.png",
    )


def _find_mode_spans(t_s: list[float], modes: list[str]) -> list[tuple[float, float, str]]:
    """Detect contiguous mode_act intervals from mode transitions."""
    if not t_s:
        return []
    spans: list[tuple[float, float, str]] = []
    start_t = t_s[0]
    cur_mode = modes[0]
    for idx in range(1, len(t_s)):
        if modes[idx] != cur_mode:
            spans.append((start_t, t_s[idx], cur_mode))
            start_t = t_s[idx]
            cur_mode = modes[idx]
    spans.append((start_t, t_s[-1], cur_mode))
    return spans


def _shade_modes(
    ax_top: Axes, ax_bot: Axes, spans: list[tuple[float, float, str]]
) -> None:
    """Shade mode_act spans on both T4 subplots with legend labels on ax_bot."""
    seen: set[str] = set()
    for t0, t1, mode in spans:
        color, label = MODE_STYLES.get(mode, (C_PURPLE, f"mod {mode}"))
        ax_top.axvspan(t0, t1, color=color, alpha=0.14)
        bot_label = label if mode not in seen else "_nolegend_"
        seen.add(mode)
        ax_bot.axvspan(t0, t1, color=color, alpha=0.14, label=bot_label)


def plot_t4(data: dict[str, list], out_dir: Path) -> Path:
    """Plot T4 mode transition response with dual y-axes and shaded mode bands."""
    t_s = data["t_s"]
    fig, (ax_top, ax_bot) = plt.subplots(2, 1, sharex=True, figsize=(9, 6), dpi=150)
    ax_vel = ax_top.twinx()

    ax_top.plot(t_s, data["pos_ref"], label="pos_ref [tur]", color=C_SKY, ls="--", lw=1.2)
    ax_top.plot(t_s, data["pos_meas"], label="pos_meas [tur]", color=C_BLUE, ls="-", lw=1.2)
    ax_vel.plot(t_s, data["vel_ref"], label="vel_ref [tur/s]", color=C_AMBER, ls="--", lw=1.2)
    ax_vel.plot(t_s, data["vel_meas"], label="vel_meas [tur/s]", color=C_ORANGE, ls="-", lw=1.2)

    ax_top.set_title("T4: Çalışma Modu Geçişi")
    ax_top.set_ylabel("Konum [tur]", color=C_BLUE)
    ax_top.tick_params(axis="y", labelcolor=C_BLUE)
    ax_vel.set_ylabel("Hız [tur/s]", color=C_ORANGE)
    ax_vel.tick_params(axis="y", labelcolor=C_ORANGE)
    ax_top.grid(True, alpha=0.3)

    h1, l1 = ax_top.get_legend_handles_labels()
    h2, l2 = ax_vel.get_legend_handles_labels()
    ax_vel.legend(h1 + h2, l1 + l2, loc="center right", fontsize=8)

    ax_bot.plot(t_s, data["u_cmd"], label="u_cmd", color=C_BLACK, lw=1.2, zorder=3)
    ax_bot.plot(t_s, data["u_pos"], label="u_pos", color=C_BLUE, ls="--", lw=0.85, zorder=4)
    ax_bot.plot(t_s, data["u_vel"], label="u_vel", color=C_ORANGE, ls=":", lw=0.95, zorder=5)
    _shade_modes(ax_top, ax_bot, _find_mode_spans(t_s, data["mode_act"]))

    ax_bot.set_ylabel("Motor komutu u_cmd [-]")
    ax_bot.set_xlabel("Zaman [s]")
    ax_bot.set_ylim(-1.1, 1.1)
    ax_bot.grid(True, alpha=0.3)
    ax_bot.legend(loc="upper right", fontsize=8, ncol=2)
    return _save_figure(fig, out_dir / "t4_mod.png")


def plot_t5(data: dict[str, list], out_dir: Path) -> Path:
    """Plot T5 simultaneous 3-PID response across four shared-time panels."""
    t_s = data["t_s"]
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(9, 8.5), dpi=150)

    panels = [
        ("pos_ref", "pos_meas", "Konum [tur]"),
        ("vel_ref", "vel_meas", "Hız [tur/s]"),
        ("acc_ref", "acc_meas", "İvme [tur/s²]"),
    ]
    for idx, (ref_key, meas_key, ylabel) in enumerate(panels):
        ax = axes[idx]
        ax.plot(t_s, data[ref_key], label=f"{ref_key} (referans)", color=C_ORANGE, ls="--", lw=1.2)
        ax.plot(t_s, data[meas_key], label=f"{meas_key} (kestirim)", color=C_BLUE, ls="-", lw=1.2)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=8)

    axes[0].set_title("T5: Üç PID Birlikte")

    ax_u = axes[3]
    ax_u.plot(t_s, data["u_pos"], label="u_pos", color=C_BLUE, lw=1.0)
    ax_u.plot(t_s, data["u_vel"], label="u_vel", color=C_ORANGE, lw=1.0)
    ax_u.plot(t_s, data["u_acc"], label="u_acc", color=C_GREEN, lw=1.0)
    ax_u.plot(t_s, data["u_cmd"], label="u_cmd (toplam)", color=C_BLACK, lw=1.4, zorder=4)
    ax_u.set_ylabel("Komut u [-]")
    ax_u.set_xlabel("Zaman [s]")
    ax_u.set_ylim(-1.1, 1.1)
    ax_u.grid(True, alpha=0.3)
    ax_u.legend(loc="upper right", fontsize=8, ncol=4)
    return _save_figure(fig, out_dir / "t5_birlikte.png")


def plot_t6(
    data_t5: dict[str, list], data_t6: dict[str, list], out_dir: Path
) -> Path:
    """Plot T6 load disturbance comparison (T5 unloaded vs T6 loaded)."""
    t5_t = data_t5["t_s"]
    t6_t = data_t6["t_s"]
    err_t5 = [r - p for r, p in zip(data_t5["pos_ref"], data_t5["plant_pos"])]
    err_t6 = [r - p for r, p in zip(data_t6["pos_ref"], data_t6["plant_pos"])]

    fig, (ax_top, ax_bot) = plt.subplots(2, 1, sharex=True, figsize=(9, 6), dpi=150)

    ax_top.axvspan(0.15, 0.25, color=C_AMBER, alpha=0.18, label="yük (0.05 N·m, 150–250 ms)")
    ax_top.plot(t5_t, err_t5, label="T5 (yüksüz)", color=C_BLUE, lw=1.2)
    ax_top.plot(t6_t, err_t6, label="T6 (yüklü)", color=C_ORANGE, lw=1.2)
    ax_top.set_title("T6: Yük Altında Üç PID")
    ax_top.set_ylabel("Konum hatası [tur]")
    ax_top.grid(True, alpha=0.3)
    ax_top.legend(loc="best", fontsize=8)

    ax_bot.axvspan(0.15, 0.25, color=C_AMBER, alpha=0.18, label="_nolegend_")
    ax_bot.plot(t5_t, data_t5["u_cmd"], label="T5 u_cmd (yüksüz)", color=C_BLUE, lw=1.2)
    ax_bot.plot(t6_t, data_t6["u_cmd"], label="T6 u_cmd (yüklü)", color=C_ORANGE, lw=1.2)
    ax_bot.set_ylabel("Motor komutu u_cmd [-]")
    ax_bot.set_xlabel("Zaman [s]")
    ax_bot.set_ylim(-1.1, 1.1)
    ax_bot.grid(True, alpha=0.3)
    ax_bot.legend(loc="best", fontsize=8)
    return _save_figure(fig, out_dir / "t6_yuk.png")


def _count_transitions(times: list[float], vals: list[int], w0: float, w1: float) -> int:
    """Count value transitions strictly inside (w0, w1]."""
    count = 0
    for idx in range(1, len(vals)):
        if w0 < times[idx] <= w1 and vals[idx] != vals[idx - 1]:
            count += 1
    return count


def _pick_encoder_window(
    series: dict[str, tuple[list[float], list[int]]], max_t_us: float
) -> tuple[float, float]:
    """Select zoomed µs window starting around first rising edge of a_in."""
    t_a, v_a = series["a_in"]
    t_b, v_b = series["b_in"]
    t_p, v_p = series["pos_cnt"]
    t0: float | None = None
    for idx in range(1, len(v_a)):
        if v_a[idx - 1] == 0 and v_a[idx] == 1:
            t0 = t_a[idx]
            break

    fallback_end = min(400.0, max_t_us) if max_t_us > 0.0 else 400.0
    if t0 is None:
        return 0.0, fallback_end

    w_start = max(0.0, t0 - 2.0)
    w_end = min(t0 + 12.0, max_t_us) if max_t_us > w_start else t0 + 12.0
    enough_ab = (
        _count_transitions(t_a, v_a, w_start, w_end) >= 4
        and _count_transitions(t_b, v_b, w_start, w_end) >= 4
    )
    if enough_ab and _count_transitions(t_p, v_p, w_start, w_end) >= 1:
        return w_start, w_end

    w_end = min(t0 + 200.0, max_t_us) if max_t_us > w_start else t0 + 200.0
    if _count_transitions(t_p, v_p, w_start, w_end) >= 1:
        return w_start, w_end
    return 0.0, fallback_end


def _slice_step(
    times: list[float], vals: list[int], w0: float, w1: float
) -> tuple[list[float], list[int]]:
    """Slice signal events for post-step plotting across [w0, w1]."""
    if not times:
        return [w0, w1], [0, 0]
    init_val = vals[0]
    out_t = [w0]
    out_v: list[int] = []
    for t, v in zip(times, vals):
        if t <= w0:
            init_val = v
        elif t <= w1:
            if not out_v:
                out_v.append(init_val)
            out_t.append(t)
            out_v.append(v)
        else:
            break
    if not out_v:
        out_v.append(init_val)
    if out_t[-1] < w1:
        out_t.append(w1)
        out_v.append(out_v[-1])
    return out_t, out_v


def plot_encoder(vcd_path: Path, out_dir: Path) -> Path | None:
    """Plot 3-panel encoder VCD waveform (a_in, b_in, pos_cnt) over zoom window."""
    if not vcd_path.is_file():
        print(f"uyari: VCD dosyasi bulunamadi, atlandi: {vcd_path}", file=sys.stderr)
        return None
    series, max_t_us = read_vcd_signals(vcd_path)
    if not any(series[name][0] for name in ("a_in", "b_in", "pos_cnt")):
        print(f"uyari: tb_encoder sinyalleri VCD'de bulunamadi: {vcd_path}", file=sys.stderr)
        return None

    w0, w1 = _pick_encoder_window(series, max_t_us)
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 6), dpi=150)
    rows = [
        ("a_in", "a_in [-]", C_BLUE, True),
        ("b_in", "b_in [-]", C_ORANGE, True),
        ("pos_cnt", "pos_cnt [sayım]", C_GREEN, False),
    ]
    for ax, (sig, ylabel, color, is_bit) in zip(axes, rows):
        ts, vs = _slice_step(*series[sig], w0, w1)
        ax.step(ts, vs, where="post", label=sig, color=color, linewidth=1.2)
        ax.set_ylabel(ylabel)
        if is_bit:
            ax.set_ylim(-0.15, 1.45)
            ax.set_yticks([0, 1])
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper left", fontsize=8 if is_bit else 9)

    axes[0].set_title("Kodlayıcı (Encoder) Dalgası — x4 Dörtlü Sayım")
    axes[2].set_xlabel("Zaman [µs]")
    axes[2].set_xlim(w0, w1)
    return _save_figure(fig, out_dir / "encoder_dalga.png")


def main() -> int:
    """Generate all simulation and encoder figures into docs/assets."""
    _configure_matplotlib()
    root = Path(__file__).resolve().parent.parent
    csv_path = root / "build" / "top" / "tb_top.csv"
    all_csv_path = root / "build" / "top" / "tb_top_all.csv"
    vcd_path = root / "build" / "encoder" / "tb_encoder.vcd"
    out_dir = root / "docs" / "assets"

    if not csv_path.is_file():
        print(f"hata: CSV dosyasi bulunamadi: {csv_path}", file=sys.stderr)
        return 1
    if not all_csv_path.is_file():
        print(
            f"hata: CSV dosyasi bulunamadi: {all_csv_path}\n"
            "uretmek icin: bash tools/sim.sh top tb_top_all sim/top_all.f",
            file=sys.stderr,
        )
        return 1

    scenarios = read_csv_by_scenario(csv_path)
    if not scenarios:
        print(f"hata: CSV dosyasi bos veya gecersiz: {csv_path}", file=sys.stderr)
        return 1

    all_scenarios = read_csv_by_scenario(all_csv_path)
    if not all_scenarios:
        print(f"hata: CSV dosyasi bos veya gecersiz: {all_csv_path}", file=sys.stderr)
        return 1

    out_dir.mkdir(parents=True, exist_ok=True)
    plotters = {1: plot_t1, 2: plot_t2, 3: plot_t3, 4: plot_t4}
    for scen_id, plotter in plotters.items():
        if scen_id in scenarios:
            plotter(scenarios[scen_id], out_dir)
        else:
            print(f"uyari: senaryo {scen_id} CSV'de yok, atlandi", file=sys.stderr)

    if 5 in all_scenarios:
        plot_t5(all_scenarios[5], out_dir)
    else:
        print("uyari: senaryo 5 tb_top_all.csv'de yok, atlandi", file=sys.stderr)

    if 5 in all_scenarios and 6 in all_scenarios:
        plot_t6(all_scenarios[5], all_scenarios[6], out_dir)
    else:
        print("uyari: senaryo 5 veya 6 tb_top_all.csv'de yok, t6_yuk.png atlandi", file=sys.stderr)

    plot_encoder(vcd_path, out_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
