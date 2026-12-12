"""Gráficas de los experimentos a partir de results/experiments.json.

- time_vs_n.png: tiempo medio frente a N, en escala logarítmica.
- hypervolume.png: hipervolumen de cada técnica por instancia.
- diversity.png: diversidad de cada técnica por instancia.
- fronts.png: frentes obtenidos, proyectados en distancia y riesgo.
"""

import argparse
import json
from pathlib import Path

from matplotlib.axes import Axes
from matplotlib.figure import Figure

from drone_routing.experiments import METHOD_NAMES

# Colores categóricos en orden fijo: cada método tiene siempre el mismo.
METHOD_COLORS = {
    "exact_bb": "#257de0",
    "geo_heuristic": "#f47230",
    "metaheuristic": "#00b894",
}
TEXT = "#191919"
TEXT_SOFT = "#666666"
GRID = "#e6e6e6"


def _style(ax: Axes) -> None:
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color(TEXT_SOFT)
    ax.tick_params(colors=TEXT_SOFT, labelcolor=TEXT, labelsize=9)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def _legend(ax: Axes, **kwargs) -> None:
    ax.legend(frameon=False, fontsize=9, labelcolor=TEXT, **kwargs)


def plot_time(results: dict, out: Path) -> None:
    fig = Figure(figsize=(6.4, 4), layout="constrained")
    ax = fig.subplots()
    ns = [e["n"] for e in results["instances"]]
    limit = results["config"]["bb_time_limit"]
    for key, label in METHOD_NAMES.items():
        ms = [e["methods"][key] for e in results["instances"]]
        means = [m["time_mean"] for m in ms]
        stds = [m["time_std"] for m in ms]
        color = METHOD_COLORS[key]
        ax.errorbar(
            ns, means, yerr=stds, color=color, linewidth=2, capsize=3, label=label
        )
        # Punto relleno: búsqueda completa. Punto hueco: cortada por el límite.
        for n, t, m in zip(ns, means, ms, strict=True):
            ax.plot(
                n,
                t,
                marker="o",
                markersize=7,
                markerfacecolor=color if m["complete"] else "white",
                markeredgecolor=color,
                markeredgewidth=2,
                zorder=3,
            )
    ax.axhline(limit, color=TEXT_SOFT, linewidth=1, linestyle="--")
    ax.annotate(
        f"límite de {limit:g} s (punto hueco: búsqueda cortada)",
        (ns[-1], limit),
        xytext=(0, -12),
        textcoords="offset points",
        ha="right",
        fontsize=8,
        color=TEXT_SOFT,
    )
    ax.set_yscale("log")
    ax.set_xticks(ns)
    ax.set_xlabel("Número de destinos (N)", color=TEXT)
    ax.set_ylabel("Tiempo medio (s, escala log)", color=TEXT)
    _style(ax)
    _legend(ax, loc="lower right")
    fig.savefig(out, dpi=200)


def _bars(results: dict, metric: str, ylabel: str, out: Path) -> None:
    fig = Figure(figsize=(6.4, 3.8), layout="constrained")
    ax = fig.subplots()
    instances = results["instances"]
    width = 0.26
    for k, (key, label) in enumerate(METHOD_NAMES.items()):
        xs = [i + (k - 1) * width for i in range(len(instances))]
        means = [e["methods"][key][f"{metric}_mean"] for e in instances]
        stds = [e["methods"][key][f"{metric}_std"] for e in instances]
        # Solo el recocido varía entre réplicas; sin variación no hay barra de error.
        ax.bar(
            xs,
            means,
            width,
            yerr=stds if any(stds) else None,
            color=METHOD_COLORS[key],
            label=label,
            edgecolor="white",
            linewidth=1,
            capsize=2,
            error_kw={"ecolor": TEXT_SOFT},
        )
    ax.set_xticks(range(len(instances)), [f"N = {e['n']}" for e in instances])
    ax.set_ylabel(ylabel, color=TEXT)
    _style(ax)
    _legend(ax, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    fig.savefig(out, dpi=200)


def plot_fronts(results: dict, out: Path) -> None:
    instances = results["instances"]
    cols = 2
    rows = (len(instances) + 1) // cols
    fig = Figure(figsize=(7.5, 3.2 * rows), layout="constrained")
    axes = fig.subplots(rows, cols, squeeze=False).ravel()
    markers = {"exact_bb": "o", "geo_heuristic": "s", "metaheuristic": "^"}
    for ax, e in zip(axes, instances, strict=False):
        for key, label in METHOD_NAMES.items():
            front = e["methods"][key]["fronts"][0]
            if not front:
                continue
            ax.scatter(
                [p[0] for p in front],
                [p[1] for p in front],
                s=28,
                marker=markers[key],
                color=METHOD_COLORS[key],
                label=label,
                edgecolors="white",
                linewidths=0.8,
                alpha=0.9,
            )
        ax.set_title(f"{e['name']} (N = {e['n']})", fontsize=10, color=TEXT, loc="left")
        ax.set_xlabel("Distancia (km)", fontsize=9, color=TEXT)
        ax.set_ylabel("Riesgo", fontsize=9, color=TEXT)
        _style(ax)
    for ax in axes[len(instances) :]:
        ax.set_visible(False)
    fig.suptitle(
        "Proyección en distancia y riesgo (las recargas no se muestran)",
        fontsize=9,
        color=TEXT_SOFT,
    )
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="outside lower center",
        ncol=3,
        frameon=False,
        fontsize=9,
        labelcolor=TEXT,
    )
    fig.savefig(out, dpi=200)


def main() -> None:
    parser = argparse.ArgumentParser(description="Gráficas de los experimentos.")
    parser.add_argument(
        "results", type=Path, nargs="?", default=Path("results/experiments.json")
    )
    parser.add_argument("--out", type=Path, default=Path("results"))
    args = parser.parse_args()

    results = json.loads(args.results.read_text())
    args.out.mkdir(parents=True, exist_ok=True)
    plot_time(results, args.out / "time_vs_n.png")
    _bars(
        results,
        "hypervolume",
        "Hipervolumen (normalizado)",
        args.out / "hypervolume.png",
    )
    _bars(
        results, "diversity", "Diversidad (distancia media)", args.out / "diversity.png"
    )
    plot_fronts(results, args.out / "fronts.png")
    print(f"Gráficas en {args.out}/")


if __name__ == "__main__":
    main()
