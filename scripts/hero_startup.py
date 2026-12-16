"""Hero figure: one start-up of the batch-fed roller-die unit, plain PI against PI + recipe
preload + revolution count. Writes docs/img/hero_startup.png.

    python scripts/hero_startup.py

One simulated run (viscosity factor 1.0, seed 0, same batch plan for both). The means over
seeds and recipes are in results/tsrd.md, section B. Simulation only, all parameters assumed.
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from xtrude.tsrd import TsrdParams  # noqa: E402
from xtrude.tsrd_sim import StartupConfig, batch_plan, learn_memory, run, startup_metrics, u_roll_for  # noqa: E402

KAPPA, SEED, P_SP = 1.0, 0, 20.0
BLUE, ORANGE, INK = "#2a6fdb", "#e07b00", "#444444"


def main() -> None:
    p = TsrdParams()
    ur = u_roll_for(p, KAPPA, P_SP)
    mem = learn_memory(run(batch_plan(910, 3, p, kappa=KAPPA), StartupConfig(), duration=200, seed=910, u_roll=ur))
    plan = batch_plan(SEED, 3, p, kappa=KAPPA)
    runs = {
        "PI only": run(plan, StartupConfig(), duration=200, seed=SEED, u_roll=ur),
        "PI + recipe preload + revolution count": run(
            plan, StartupConfig(memory=mem, use_preload=True, use_rev_count=True), duration=200, seed=SEED, u_roll=ur),
    }
    t0 = min(startup_metrics(lg, P_SP)["t_first"] for lg in runs.values())
    fig, ax = plt.subplots(2, 1, figsize=(8.0, 5.6), sharex=True, constrained_layout=True)
    for (name, lg), col in zip(runs.items(), (BLUE, ORANGE)):
        m = startup_metrics(lg, P_SP)
        t = lg.arr("t") - t0
        lab = f"{name}: settles in {m['Ts']:.0f} s, peak {m['P_peak']:.1f} bar"
        ax[0].plot(t, lg.arr("P"), color=col, lw=2.0, label=lab)
        ax[1].plot(t, lg.arr("N"), color=col, lw=2.0, label=name)
    ax[0].axhspan(0.9 * P_SP, 1.1 * P_SP, color="#cccccc", alpha=0.35, lw=0, zorder=0, label="setpoint +-10 %")
    ax[0].set_ylabel("Chamber pressure, bar")
    ax[0].set_title("Start-up after the first batch drop (simulation, assumed parameters)", loc="left", fontsize=11)
    ax[0].legend(loc="lower right", fontsize=8.5, frameon=False)
    ax[1].axhline(mem.n_ss, color=INK, lw=0.8, ls=":")
    ax[1].text(22, mem.n_ss - 1.0, f"remembered steady speed {mem.n_ss:.1f} rpm", fontsize=8, color=INK)
    ax[1].set_ylabel("Screw speed, rpm")
    ax[1].set_ylim(8, 17)
    ax[1].set_xlabel("Time from the first pressure reading, s")
    ax[1].set_xlim(-20, 60)
    for a in ax:
        a.grid(color="#e6e6e6", lw=0.6)
        a.spines[["top", "right"]].set_visible(False)
    out = ROOT / "docs" / "img" / "hero_startup.png"
    fig.savefig(out, dpi=140)
    plt.close(fig)
    print(out)


if __name__ == "__main__":
    main()
