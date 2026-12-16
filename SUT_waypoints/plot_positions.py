"""Plot x/y/z time histories (measured vs target) for SUT runs.
Usage: python3 plot_positions.py results_YYYYMMDD_HHMMSS [more runs...]
Saves positions_<run>.png inside each run folder."""
import sys, glob, os
import pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
for run in sys.argv[1:]:
    d = os.path.join(base, run)
    files = sorted(glob.glob(f"{d}/sut_log_*_cf*.csv"), key=lambda f: int(f.split("_cf")[-1][:-4]))
    dfs = {os.path.basename(f).split("_")[-1][:-4]: pd.read_csv(f) for f in files}
    t0 = min(df.time.min() for df in dfs.values())
    fig, axs = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    cmap = plt.get_cmap("tab10")
    for i, (name, df) in enumerate(dfs.items()):
        t = (df.time - t0).to_numpy()
        for ax, c in zip(axs, "xyz"):
            ax.plot(t, df[c].to_numpy(), color=cmap(i), lw=1.3, label=name)
            ax.plot(t, df[f"target_{c}"].to_numpy(), color=cmap(i), lw=0.9, ls="--", alpha=0.7)
    # shade phases using cf1
    ref = dfs[next(iter(dfs))]; tr = ref.time - t0
    seg = (ref.phase != ref.phase.shift()).cumsum()
    for k, (_, g) in enumerate(ref.groupby(seg)):
        ts, te = tr[g.index[0]], tr[g.index[-1]]
        for ax in axs:
            if k % 2: ax.axvspan(ts, te, color="0.92", zorder=0)
        axs[0].text((ts+te)/2, 1.02, g.phase.iloc[0], transform=axs[0].get_xaxis_transform(),
                    ha="center", fontsize=7, rotation=45)
    for ax, c in zip(axs, "xyz"):
        ax.set_ylabel(f"{c} [m]"); ax.grid(alpha=0.3)
    axs[-1].set_xlabel("time [s]")
    axs[0].legend(ncol=8, loc="upper center", bbox_to_anchor=(0.5, 1.28), fontsize=8, frameon=False)
    fig.suptitle(f"{run}  (solid = measured, dashed = target)", y=0.995)
    fig.tight_layout()
    out = os.path.join(d, f"positions_{run}.png")
    fig.savefig(out, dpi=140); print(out)
