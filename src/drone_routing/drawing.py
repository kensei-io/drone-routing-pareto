"""Dibujo de mapas: zonas, puntos y caminos o rutas del dron."""

import argparse
from pathlib import Path

from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.patches import Circle
from matplotlib.patches import Polygon as PolygonPatch

from drone_routing.geometry import Point
from drone_routing.instance import Instance, load_instance
from drone_routing.network import Network, build_network

COLORS = {
    "no_fly": "#e24b4a",
    "sensitive": "#ef9f27",
    "hub": "#534ab7",
    "destination": "#1d9e75",
    "station": "#378add",
    "path": "#534ab7",
}


def draw_map(ax: Axes, instance: Instance) -> None:
    """Dibuja las zonas y los puntos del mapa, con el número de cada punto."""
    for poly in instance.no_fly:
        ax.add_patch(
            PolygonPatch(
                poly,
                closed=True,
                facecolor=COLORS["no_fly"],
                alpha=0.35,
                edgecolor=COLORS["no_fly"],
                linewidth=1,
            )
        )
    for zone in instance.sensitive:
        ax.add_patch(
            Circle(
                zone.center,
                zone.radius,
                facecolor=COLORS["sensitive"],
                alpha=0.25,
                edgecolor=COLORS["sensitive"],
                linestyle="--",
                linewidth=1,
            )
        )

    hx, hy = instance.hub
    ax.plot(hx, hy, "s", color=COLORS["hub"], markersize=10, label="Hub", zorder=3)
    xs, ys = zip(*instance.destinations, strict=True)
    ax.plot(
        xs,
        ys,
        "o",
        color=COLORS["destination"],
        markersize=8,
        label="Destino",
        zorder=3,
    )
    if instance.stations:
        xs, ys = zip(*instance.stations, strict=True)
        ax.plot(
            xs,
            ys,
            "D",
            color=COLORS["station"],
            markersize=8,
            label="Recarga",
            zorder=3,
        )
    for idx, (x, y) in enumerate(instance.points):
        ax.annotate(
            str(idx), (x, y), xytext=(5, 5), textcoords="offset points", fontsize=9
        )

    ax.set_aspect("equal")
    ax.set_xlabel("x (Km)")
    ax.set_ylabel("y (Km)")
    ax.grid(True, color="#dddddd", linewidth=0.6)
    ax.spines[["top", "right"]].set_visible(False)


def draw_paths(ax: Axes, paths: list[list[Point]], **style) -> None:
    """Dibuja una lista de caminos (cada uno, una lista de puntos)."""
    for path in paths:
        xs, ys = zip(*path, strict=True)
        ax.plot(xs, ys, color=COLORS["path"], linewidth=1.5, **style)


def plot_hub_paths(instance: Instance, network: Network, out: Path) -> Path:
    """Guarda una imagen con los caminos desde el Hub a cada destino."""
    fig = Figure(figsize=(7, 6), layout="constrained")
    ax = fig.subplots()
    draw_map(ax, instance)
    paths = [network.paths[0][j] for j in range(1, instance.n_destinations + 1)]
    draw_paths(ax, paths, alpha=0.8)
    ax.set_title(f"{instance.name}. Caminos desde el Hub", loc="left")
    ax.legend(frameon=False, fontsize=9, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Dibuja un mapa y los caminos desde el hub."
    )
    parser.add_argument("instance", type=Path, help="archivo .json de la instancia")
    parser.add_argument("output", type=Path, help="imagen PNG de salida")
    args = parser.parse_args()
    instance = load_instance(args.instance)
    print(plot_hub_paths(instance, build_network(instance), args.output))


if __name__ == "__main__":
    main()
