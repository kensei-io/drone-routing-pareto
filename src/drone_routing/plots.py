"""Gráficas de los experimentos a partir de results/experiments.json.

- time_vs_n.png: tiempo medio frente a N, en escala logarítmica.
- hypervolume.png: hipervolumen de cada técnica por instancia.
- diversity.png: diversidad de cada técnica por instancia.
- quality.png: las dos anteriores juntas, como aparecen en la memoria.
- fronts.png: frentes obtenidos, proyectados en distancia y riesgo.

Los números usan coma decimal, como el texto de la memoria.
"""

import argparse
import json
import math
from pathlib import Path

from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator

from drone_routing.experiments import METHOD_NAMES, REFERENCE

# Colores categóricos en orden fijo: cada método tiene siempre el mismo.
METHOD_COLORS = {
    "exact_bb": "#257de0",
    "geo_heuristic": "#f47230",
    "metaheuristic": "#00b894",
}
TEXT = "#191919"
TEXT_SOFT = "#666666"
GRID = "#e6e6e6"
CUT_HATCH = "////"  # barras de la ramificación y poda cortada por tiempo
HV_LABEL = "Hipervolumen (normalizado en cada instancia)"
DIVERSITY_LABEL = "Diversidad (distancia media entre rutas)"


def _comma(x: float, _pos: int | None = None) -> str:
    """Etiqueta con coma decimal y sin ceros sobrantes (0,001 en vez de 1e-03)."""
    text = f"{x:g}"
    if "e" in text:  # muy pequeño o muy grande: sin notación científica
        text = f"{x:.10f}".rstrip("0").rstrip(".")
    return text.replace(".", ",")


def _style(ax: Axes, comma_x: bool = False) -> None:
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color(TEXT_SOFT)
    ax.tick_params(colors=TEXT_SOFT, labelcolor=TEXT, labelsize=9)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    if ax.get_yscale() == "linear":
        ax.yaxis.set_major_formatter(FuncFormatter(_comma))
    if comma_x:
        ax.xaxis.set_major_formatter(FuncFormatter(_comma))


def plot_time(results: dict, out: Path) -> None:
    fig = Figure(figsize=(6.4, 4.6), layout="constrained")
    ax = fig.subplots()
    ns = [e["n"] for e in results["instances"]]
    limit = results["config"]["bb_time_limit"]
    handles = []
    for key, label in METHOD_NAMES.items():
        ms = [e["methods"][key] for e in results["instances"]]
        means = [m["time_mean"] for m in ms]
        stds = [m["time_std"] for m in ms]
        color = METHOD_COLORS[key]
        ax.errorbar(ns, means, yerr=stds, color=color, linewidth=2, capsize=3)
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
        handles.append(
            Line2D(
                [], [], color=color, linewidth=2, marker="o", markersize=6, label=label
            )
        )
    # En la leyenda van por separado la línea del límite y el punto hueco.
    handles.append(
        Line2D(
            [],
            [],
            color=TEXT_SOFT,
            linewidth=1,
            linestyle="--",
            label=f"Límite de tiempo ({limit:g} s)",
        )
    )
    handles.append(
        Line2D(
            [],
            [],
            linestyle="none",
            marker="o",
            markersize=6,
            markerfacecolor="white",
            markeredgecolor=TEXT_SOFT,
            markeredgewidth=1.5,
            label="Búsqueda cortada por el límite",
        )
    )
    ax.axhline(limit, color=TEXT_SOFT, linewidth=1, linestyle="--")
    # Escala logarítmica con números normales (0,01; 0,1; 1; 10…) en lugar de
    # potencias de 10, solo con las marcas de cada década y sin márgenes vacíos.
    ax.set_yscale("log")
    times = [
        m["time_mean"] for e in results["instances"] for m in e["methods"].values()
    ]
    bottom, top = min(times) / 2, max(max(times), limit) * 2
    ax.set_ylim(bottom, top)
    decades = range(math.ceil(math.log10(bottom)), math.floor(math.log10(top)) + 1)
    ax.yaxis.set_major_locator(FixedLocator([10.0**k for k in decades]))
    ax.yaxis.set_major_formatter(FuncFormatter(_comma))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_xticks(ns)
    ax.set_xlabel("Número de destinos (N)", color=TEXT)
    ax.set_ylabel("Tiempo medio por ejecución (s, escala log)", color=TEXT)
    _style(ax)
    fig.legend(
        handles=handles,
        loc="outside lower center",
        ncol=2,
        frameon=False,
        fontsize=9,
        labelcolor=TEXT,
    )
    fig.savefig(out, dpi=200)


def _draw_bars(
    ax: Axes, results: dict, metric: str, ylabel: str
) -> tuple[list, list[str]]:
    """Barras de una métrica por instancia y método; devuelve la leyenda."""
    instances = results["instances"]
    width = 0.26
    any_cut = False
    for k, (key, label) in enumerate(METHOD_NAMES.items()):
        xs = [i + (k - 1) * width for i in range(len(instances))]
        ms = [e["methods"][key] for e in instances]
        means = [m[f"{metric}_mean"] for m in ms]
        stds = [m[f"{metric}_std"] for m in ms]
        bars = ax.bar(
            xs,
            means,
            width,
            color=METHOD_COLORS[key],
            label=label,
            edgecolor="white",
            linewidth=1,
        )
        # Barra de error solo donde hay variación entre réplicas (el recocido
        # con N > 10). Con desviación 0 matplotlib dibujaría igualmente una
        # rayita encima de la barra.
        varied = [(x, y, d) for x, y, d in zip(xs, means, stds, strict=True) if d > 0]
        if varied:
            vx, vy, vd = zip(*varied, strict=True)
            ax.errorbar(
                vx, vy, yerr=vd, fmt="none", ecolor=TEXT_SOFT, capsize=2, linewidth=1
            )
        for bar, m in zip(bars, ms, strict=True):
            if not m["complete"]:
                bar.set_hatch(CUT_HATCH)
                any_cut = True
    if metric == "hypervolume":
        best = REFERENCE[0] * REFERENCE[1] * REFERENCE[2]
        ax.axhline(best, color=TEXT_SOFT, linewidth=1, linestyle="--")
        ax.annotate(
            f"máximo posible ({_comma(round(best, 3))})",
            (len(instances) - 0.5, best),
            xytext=(0, 3),
            textcoords="offset points",
            ha="right",
            fontsize=8,
            color=TEXT_SOFT,
        )
    ax.set_xticks(range(len(instances)), [f"N = {e['n']}" for e in instances])
    ax.set_ylabel(ylabel, color=TEXT)
    _style(ax)
    handles, labels = ax.get_legend_handles_labels()
    if any_cut:
        handles.append(Patch(facecolor="white", edgecolor=TEXT_SOFT, hatch=CUT_HATCH))
        labels.append("Búsqueda cortada por tiempo")
    return handles, labels


def _bars(results: dict, metric: str, ylabel: str, out: Path) -> None:
    fig = Figure(figsize=(6.4, 3.8), layout="constrained")
    ax = fig.subplots()
    handles, labels = _draw_bars(ax, results, metric, ylabel)
    ax.legend(
        handles,
        labels,
        frameon=False,
        fontsize=9,
        labelcolor=TEXT,
        loc="upper left",
        bbox_to_anchor=(1.0, 1.0),
    )
    fig.savefig(out, dpi=200)


def plot_quality(results: dict, out: Path) -> None:
    """Hipervolumen y diversidad en una sola figura, con la leyenda común debajo.

    Es la versión de las dos gráficas anteriores que usa la memoria, donde no
    hay espacio para ponerlas por separado.
    """
    fig = Figure(figsize=(8.2, 3.9), layout="constrained")
    ax_hv, ax_div = fig.subplots(1, 2)
    handles, labels = _draw_bars(ax_hv, results, "hypervolume", HV_LABEL)
    _draw_bars(ax_div, results, "diversity", DIVERSITY_LABEL)
    fig.legend(
        handles,
        labels,
        loc="outside lower center",
        ncol=4,
        frameon=False,
        fontsize=9,
        labelcolor=TEXT,
    )
    fig.savefig(out, dpi=200)


def _label_recharges(ax: Axes, points: list[list[float]]) -> None:
    """Escribe las recargas junto a cada punto, sin repetir etiquetas solapadas.

    Si dos puntos con las mismas recargas están muy cerca (a menos del 3 % del
    rango de cada eje), solo se etiqueta el primero.
    """
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    dx = (max(xs) - min(xs)) or 1.0
    dy = (max(ys) - min(ys)) or 1.0
    placed: list[tuple[float, float, float]] = []
    for x, y, r in points:
        near = any(
            r == pr and abs(x - px) / dx < 0.03 and abs(y - py) / dy < 0.03
            for px, py, pr in placed
        )
        if near:
            continue
        placed.append((x, y, r))
        ax.annotate(
            str(int(r)),
            (x, y),
            xytext=(4, 3),
            textcoords="offset points",
            fontsize=6,
            color=TEXT_SOFT,
        )


def plot_fronts(results: dict, out: Path) -> None:
    """Frentes de la primera réplica, en distancia y riesgo.

    El número junto a cada punto son sus recargas: sin él, dos rutas con
    distinto número de recargas parecerían dominarse en el plano. La
    ramificación y poda se dibuja con cruces encima de los demás: el centro de
    la cruz marca el punto exacto y deja ver si coincide con un triángulo del
    recocido o un cuadrado de la heurística.
    """
    instances = results["instances"]
    cols = 2
    rows = (len(instances) + 1) // cols
    fig = Figure(figsize=(7.5, 3.3 * rows), layout="constrained")
    axes = fig.subplots(rows, cols, squeeze=False).ravel()
    styles = {
        "exact_bb": {"marker": "+", "s": 45, "linewidths": 1.3, "zorder": 3},
        "geo_heuristic": {"marker": "s", "s": 26, "linewidths": 0.6},
        "metaheuristic": {"marker": "^", "s": 26, "linewidths": 0.6},
    }
    for ax, e in zip(axes, instances, strict=False):
        fronts = {k: e["methods"][k]["fronts"][0] for k in METHOD_NAMES}
        points = [p for f in fronts.values() for p in f]
        recharges = {p[2] for p in points}
        for key, label in METHOD_NAMES.items():
            front = fronts[key]
            if not front:
                continue
            # La cruz no tiene relleno; a los demás se les pone borde blanco.
            edge = {} if key == "exact_bb" else {"edgecolors": "white"}
            ax.scatter(
                [p[0] for p in front],
                [p[1] for p in front],
                label=label,
                color=METHOD_COLORS[key],
                **edge,
                **styles[key],
            )
        title = f"{e['name']} (N = {e['n']})"
        if len(recharges) == 1:
            title += f", todas con {int(next(iter(recharges)))} recargas"
        else:
            _label_recharges(ax, points)
        ax.set_title(title, fontsize=10, color=TEXT, loc="left")
        ax.set_xlabel("Distancia (km)", fontsize=9, color=TEXT)
        ax.set_ylabel("Riesgo", fontsize=9, color=TEXT)
        _style(ax, comma_x=True)
    for ax in axes[len(instances) :]:
        ax.set_visible(False)
    fig.suptitle(
        "Frentes proyectados en distancia y riesgo. El número junto a cada punto "
        "son sus recargas (recocido: semilla 0)",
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
    _bars(results, "hypervolume", HV_LABEL, args.out / "hypervolume.png")
    _bars(results, "diversity", DIVERSITY_LABEL, args.out / "diversity.png")
    plot_quality(results, args.out / "quality.png")
    plot_fronts(results, args.out / "fronts.png")
    print(f"Gráficas en {args.out}/")


if __name__ == "__main__":
    main()
