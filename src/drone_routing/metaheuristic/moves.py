"""Movimientos de vecindad sobre el orden de visita.

Los tres devuelven una lista nueva y dejan la original intacta:

- 2-opt: invierte un tramo de la ruta (deshace cruces).
- Intercambio: cambia de sitio dos destinos.
- Reubicación: saca un destino y lo mete en otra posición.
"""

import random


def two_opt_move(order: list[int], rng: random.Random) -> list[int]:
    i, j = sorted(rng.sample(range(len(order)), 2))
    return order[:i] + order[i : j + 1][::-1] + order[j + 1 :]


def swap_move(order: list[int], rng: random.Random) -> list[int]:
    i, j = rng.sample(range(len(order)), 2)
    new = list(order)
    new[i], new[j] = new[j], new[i]
    return new


def relocate_move(order: list[int], rng: random.Random) -> list[int]:
    i, j = rng.sample(range(len(order)), 2)
    new = list(order)
    new.insert(j, new.pop(i))
    return new


MOVES = (two_opt_move, swap_move, relocate_move)


def random_neighbor(order: list[int], rng: random.Random) -> list[int]:
    """Aplica uno de los tres movimientos, elegido al azar."""
    if len(order) < 2:
        return list(order)
    return rng.choice(MOVES)(order, rng)
