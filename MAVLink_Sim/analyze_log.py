"""
Summarise and plot the CSV log written by interface_manager.py.

Prints a text summary (run length, every link switch with the distance it
happened at, time spent on each link, outages) and, if matplotlib is
installed, plots distance, RSSI and measured probe loss over time with the
active link shaded in the background.

Run (after a simulation run has written logs/link_log.csv):
    python analyze_log.py                       # summary + interactive plot
    python analyze_log.py --save link_plot.png  # write the plot to a file instead
    python analyze_log.py --no-plot             # text summary only
    python analyze_log.py --log path/to/link_log.csv

matplotlib is optional (pip install matplotlib); the summary needs only the
standard library.
"""

import argparse
import csv
from pathlib import Path

import sim_config as cfg

DEFAULT_LOG = Path(__file__).resolve().parent.parent / "logs" / "link_log.csv"
LINK_NAMES = {"wifi": "Wi-Fi", "lora": "LoRa"}
LINK_COLORS = {"wifi": "#3b82f6", "lora": "#f59e0b"}


def _num(value):
    return None if value in ("", None) else float(value)


def load_log(path):
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({
                "t": float(r["time_s"]), "distance": float(r["distance_m"]),
                "active": r["active"], "state": r["state"],
                "wifi_rssi": _num(r["wifi_rssi"]), "lora_rssi": _num(r["lora_rssi"]),
                "wifi_loss": _num(r["wifi_meas_loss"]), "lora_loss": _num(r["lora_meas_loss"]),
                "wifi_jammed": r["wifi_jammed"] == "1", "lora_jammed": r["lora_jammed"] == "1",
            })
    return rows


def summarise(rows):
    """Return a dict with switches, time per link and outage time."""
    switches = []
    time_on = {"wifi": 0.0, "lora": 0.0}
    down_time = 0.0
    for prev, cur in zip(rows, rows[1:]):
        dt = cur["t"] - prev["t"]
        if prev["state"] == "BOTH_DOWN":
            down_time += dt
        elif prev["state"] != "WAITING":
            time_on[prev["active"]] = time_on.get(prev["active"], 0.0) + dt
        if cur["active"] != prev["active"]:
            jam = [LINK_NAMES[k] for k in ("wifi", "lora") if cur[f"{k}_jammed"]]
            switches.append({"t": cur["t"], "to": cur["active"], "distance": cur["distance"],
                             "wifi_rssi": cur["wifi_rssi"], "jammed": jam})
    return {"duration": rows[-1]["t"] - rows[0]["t"] if rows else 0.0,
            "max_distance": max((r["distance"] for r in rows), default=0.0),
            "switches": switches, "time_on": time_on, "down_time": down_time}


def print_summary(path, rows, s):
    print(f"Log: {path}  ({len(rows)} samples, {s['duration']:.0f} s, "
          f"max distance {s['max_distance']:.0f} m)")
    total = sum(s["time_on"].values()) or 1.0
    for key, secs in s["time_on"].items():
        print(f"  time on {LINK_NAMES[key]:<5}: {secs:6.1f} s ({secs / total * 100:4.1f}%)")
    print(f"  both links down: {s['down_time']:.1f} s")
    print(f"  link switches  : {len(s['switches'])}")
    for sw in s["switches"]:
        extra = f", jammed: {', '.join(sw['jammed'])}" if sw["jammed"] else ""
        rssi = "" if sw["wifi_rssi"] is None else f", Wi-Fi RSSI {sw['wifi_rssi']:.0f} dBm"
        print(f"    t={sw['t']:7.1f} s  -> {LINK_NAMES[sw['to']]:<5} at {sw['distance']:5.0f} m{rssi}{extra}")


def plot(rows, save_to=None):
    try:
        import matplotlib
        if save_to:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed; skipping the plot (pip install matplotlib).")
        return

    t = [r["t"] for r in rows]
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)

    # Shade each span by the link that was active
    for ax in axes:
        start = 0
        for i in range(1, len(rows) + 1):
            if (i == len(rows) or rows[i]["active"] != rows[start]["active"]
                    or rows[i]["state"] != rows[start]["state"]):
                end_t = rows[i]["t"] if i < len(rows) else rows[-1]["t"]
                color = "#ef4444" if rows[start]["state"] == "BOTH_DOWN" else LINK_COLORS[rows[start]["active"]]
                ax.axvspan(rows[start]["t"], end_t, color=color, alpha=0.10, lw=0)
                start = i

    axes[0].plot(t, [r["distance"] for r in rows], color="black")
    axes[0].set_ylabel("distance (m)")
    axes[0].set_title("Dual-link run (background: blue = Wi-Fi active, amber = LoRa active, red = both down)")

    for key in ("wifi", "lora"):
        axes[1].plot(t, [r[f"{key}_rssi"] for r in rows], color=LINK_COLORS[key], label=f"{LINK_NAMES[key]} RSSI")
    axes[1].axhline(cfg.WIFI_RSSI_THRESHOLD_DBM, color="#ef4444", ls="--", lw=1, label="leave Wi-Fi below")
    axes[1].axhline(cfg.WIFI_RSSI_THRESHOLD_DBM + cfg.RSSI_HYSTERESIS_DB, color="#22c55e", ls="--", lw=1,
                    label="return to Wi-Fi above")
    axes[1].set_ylabel("RSSI (dBm)")
    axes[1].legend(loc="lower left", fontsize=8)

    for key in ("wifi", "lora"):
        loss = [float("nan") if r[f"{key}_loss"] is None else r[f"{key}_loss"] * 100 for r in rows]
        axes[2].plot(t, loss, color=LINK_COLORS[key], label=f"{LINK_NAMES[key]} measured loss")
    axes[2].axhline(cfg.MAX_USABLE_LOSS * 100, color="#ef4444", ls="--", lw=1, label="max usable loss")
    axes[2].set_ylabel("probe loss (%)")
    axes[2].set_xlabel("time since start (s)")
    axes[2].set_ylim(-2, 102)
    axes[2].legend(loc="upper left", fontsize=8)

    for ax in axes:
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=120)
        print(f"Plot written to {save_to}")
    else:
        plt.show()


def parse_args():
    parser = argparse.ArgumentParser(description="Summarise/plot an interface_manager.py CSV log")
    parser.add_argument("--log", default=str(DEFAULT_LOG), help="CSV log path (default: %(default)s)")
    parser.add_argument("--save", metavar="PNG", help="write the plot to this file instead of showing it")
    parser.add_argument("--no-plot", action="store_true", help="print the summary only")
    return parser.parse_args()


def main():
    args = parse_args()
    path = Path(args.log)
    if not path.exists():
        print(f"Log file '{path}' not found. Run the simulation first (python run_demo.py).")
        return 1
    rows = load_log(path)
    if len(rows) < 2:
        print(f"Log file '{path}' has too few samples; let the simulation run a little longer.")
        return 1
    print_summary(path, rows, summarise(rows))
    if not args.no_plot:
        plot(rows, args.save)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
