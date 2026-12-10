"""Dibujo de mapas: zonas, puntos y caminos o rutas del dron."""

import argparse
from itertools import pairwise
from pathlib import Path

from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.patches import Circle
from matplotlib.patches import Polygon as PolygonPatch

from drone_routing.evaluation import Solution, evaluate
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
    "route": "#2c2c2a",
}
MARKER_SIZE = 14  # en puntos; deja sitio al número del punto dentro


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
    ax.plot(hx, hy, "s", color=COLORS["hub"], markersize=15, label="Hub", zorder=3)
    xs, ys = zip(*instance.destinations, strict=True)
    ax.plot(
        xs,
        ys,
        "o",
        color=COLORS["destination"],
        markersize=MARKER_SIZE,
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
            markersize=MARKER_SIZE,
            label="Recarga",
            zorder=3,
        )
    for idx, (x, y) in enumerate(instance.points):
        # El número va dentro del marcador para que no lo tapen las rutas
        ax.text(
            x,
            y,
            str(idx),
            ha="center",
            va="center",
            color="white",
            fontsize=7,
            fontweight="bold",
            zorder=4,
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
    ax.legend(
        frameon=False,
        fontsize=9,
        markerscale=0.6,
        loc="upper left",
        bbox_to_anchor=(1.0, 1.0),
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    return out


def draw_route(ax: Axes, network: Network, solution: Solution) -> None:
    """Dibuja una ruta completa con flechas que indican el sentido de vuelo."""
    for u, v in pairwise(solution.stops):
        path = network.paths[u][v]
        xs, ys = zip(*path, strict=True)
        ax.plot(xs, ys, color=COLORS["route"], linewidth=1.6, zorder=2)
        # Flecha en el tramo central del camino
        k = (len(path) - 1) // 2
        ax.annotate(
            "",
            xy=path[k + 1],
            xytext=path[k],
            arrowprops={
                "arrowstyle": "-|>",
                "color": COLORS["route"],
                "lw": 1.6,
                # Si la flecha llega a un punto, se detiene en el borde del marcador
                "shrinkB": MARKER_SIZE / 2 + 1 if k + 2 == len(path) else 0,
            },
            zorder=2,
        )


def plot_route(
    instance: Instance, network: Network, order: list[int], out: Path
) -> Path:
    """Guarda una imagen con la ruta que visita los destinos en el orden dado."""
    solution = evaluate(order, network, instance)
    if not solution.feasible:
        raise ValueError(f"La ruta {order} no es factible con esta batería")
    fig = Figure(figsize=(7, 6), layout="constrained")
    ax = fig.subplots()
    draw_map(ax, instance)
    draw_route(ax, network, solution)
    ax.set_title(
        f"{instance.name}. Ruta {' > '.join(map(str, solution.stops))}\n"
        f"{solution.distance:.2f} km, riesgo {solution.risk:.2f}, "
        f"{solution.recharges} recarga(s)",
        loc="left",
        fontsize=10,
    )
    ax.legend(
        frameon=False,
        fontsize=9,
        markerscale=0.6,
        loc="upper left",
        bbox_to_anchor=(1.0, 1.0),
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Dibuja un mapa con los caminos desde el hub o una ruta."
    )
    parser.add_argument("instance", type=Path, help="archivo .json de la instancia")
    parser.add_argument("output", type=Path, help="imagen PNG de salida")
    parser.add_argument(
        "--route",
        help="orden de destinos separado por comas (p. ej. 1,2,3); "
        "si se indica, se dibuja esa ruta en lugar de los caminos desde el hub",
    )
    args = parser.parse_args()
    instance = load_instance(args.instance)
    network = build_network(instance)
    if args.route:
        order = [int(x) for x in args.route.split(",")]
        print(plot_route(instance, network, order, args.output))
    else:
        print(plot_hub_paths(instance, network, args.output))


if __name__ == "__main__":
    main()
