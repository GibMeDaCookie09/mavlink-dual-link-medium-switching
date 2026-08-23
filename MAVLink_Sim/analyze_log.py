"""
Plots an interface_manager.py CSV log (distance/RSSI/loss/active-link over time).

Requires pandas and matplotlib (not in the main requirements.txt -- this is an
offline analysis tool, not part of the running system).

Run:
    python mavlink_im_daemon.py            # or the hotspot/manual variant, generates the CSV
    python analyze_log.py                  # reads ./im_daemon_log.csv by default
    python analyze_log.py --log path/to/im_daemon_log.csv
"""

import argparse

import pandas as pd
import matplotlib.pyplot as plt

DEFAULT_LOG = "im_daemon_log.csv"


def analyze_and_plot_log(log_path):
    try:
        df = pd.read_csv(log_path)
    except FileNotFoundError:
        print(f"Error: Log file '{log_path}' not found. Run interface_manager.py first.")
        return
    except pd.errors.EmptyDataError:
        print("Error: Log file is empty. Run the daemon for a few seconds to generate data.")
        return

    print(f"Successfully loaded {len(df)} data points from {log_path}.")

    link_mapping = {"Wi-Fi": 1.0, "LoRa": 0.0}
    df["ActiveLink_Val"] = df["ActiveLink"].map(link_mapping)
    df["WiFi_Reliability"] = 1 - df["WiFi_Loss"]
    df["LoRa_Reliability"] = 1 - df["LoRa_Loss"]

    fig, ax1 = plt.subplots(figsize=(12, 6))

    color_rssi = "tab:blue"
    ax1.set_xlabel("Distance from GCS (m)")
    ax1.set_ylabel("RSSI (dBm) / Reliability", color=color_rssi)
    ax1.plot(df["Distance_m"], df["RSSI"], color=color_rssi, label="RSSI", linestyle="-")
    ax1.tick_params(axis="y", labelcolor=color_rssi)
    ax1.plot(df["Distance_m"], df["WiFi_Reliability"], color="tab:green", linestyle="--",
              label="WiFi Reliability (1 - Loss)")
    ax1.plot(df["Distance_m"], df["LoRa_Reliability"], color="tab:orange", linestyle=":",
              label="LoRa Reliability (1 - Loss)")
    ax1.legend(loc="lower left")
    ax1.grid(True)

    ax2 = ax1.twinx()
    color_link = "tab:red"
    ax2.set_ylabel("Active Link Status", color=color_link)
    ax2.plot(df["Distance_m"], df["ActiveLink_Val"], color=color_link, linestyle="none",
              marker=".", markersize=5, label="Active Link")
    ax2.tick_params(axis="y", labelcolor=color_link)
    ax2.set_yticks([0.0, 1.0])
    ax2.set_yticklabels(["LoRa Active", "Wi-Fi Active"])
    ax2.set_ylim(-0.1, 1.1)

    plt.title("Interface Manager Link Performance vs. Distance")
    fig.tight_layout()
    plt.show()


def parse_args():
    parser = argparse.ArgumentParser(description="Plot an Interface Manager CSV log")
    parser.add_argument("--log", default=DEFAULT_LOG,
                         help="path to the CSV log (default: %(default)s)")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    analyze_and_plot_log(args.log)
