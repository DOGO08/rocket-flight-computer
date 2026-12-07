#!/usr/bin/env python3
"""SD karttaki ucus kaydini (FLTxxx.CSV) grafige donusturur.

Kullanim:
    python3 tools/plot_log.py FLT000.CSV [cikti.png]

Gerekli: pip install matplotlib pandas
"""
import sys
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLORS = {"PAD": "#e8e8e8", "BOOST": "#ffd9a8", "COAST": "#cfe8ff", "APOGEE": "#ffb3b3",
          "DESCENT": "#d8f0d0", "MAIN_D": "#b8e6c4", "LATE_D": "#ffc6e8", "LANDED": "#e8e8e8"}

def main(path, out):
    df = pd.read_csv(path, comment="#")
    df["t"] = (df["t_ms"] - df["t_ms"].iloc[0]) / 1000.0
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for a, col, lab in zip(ax, ["rel_alt_m", "vel_ms", "total_g"],
                           ["Irtifa [m]", "Hiz [m/s]", "Toplam ivme [g]"]):
        a.plot(df["t"], df[col], lw=1)
        a.set_ylabel(lab); a.grid(alpha=.3)
        # durum bolgelerini boya
        start = 0
        for i in range(1, len(df) + 1):
            if i == len(df) or df["state"].iloc[i] != df["state"].iloc[start]:
                a.axvspan(df["t"].iloc[start], df["t"].iloc[i - 1], color=COLORS.get(df["state"].iloc[start], "w"), alpha=.6, lw=0)
                start = i
    ax[0].set_title(f"{path}   tepe: {df['rel_alt_m'].max():.0f} m   "
                    f"durumlar: {' > '.join(dict.fromkeys(df['state']))}")
    ax[2].set_xlabel("Zaman [s]")
    fig.tight_layout(); fig.savefig(out, dpi=130)
    print("yazildi:", out)

if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "ucus.png")
