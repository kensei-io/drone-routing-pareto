# Atajos para reproducir el proyecto. Requiere uv.

INSTANCES := data/instances/n10.json data/instances/n15.json data/instances/n20.json data/instances/n25.json
REPLICAS ?= 5
BB_TIME_LIMIT ?= 120
INSTANCE ?= data/instances/example.json

.PHONY: all test lint run instances experiments plots map quick

# make: tests, experimentos completos, gráficas y mapa
all: test experiments plots map

test:
	uv run pytest

lint:
	uv run ruff check .
	uv run ruff format --check .

# Ejecuta los tres métodos sobre una instancia: make run INSTANCE=data/instances/n10.json
run:
	uv run drone-routing $(INSTANCE)

# Regenera las instancias de N = 10, 15, 20 y 25 (siempre las mismas)
instances:
	uv run python -m drone_routing.generator

# Tarda unos minutos: la ramificación y poda agota su límite desde N = 15
experiments:
	uv run python -m drone_routing.experiments $(INSTANCES) --replicas $(REPLICAS) --bb-time-limit $(BB_TIME_LIMIT)

plots:
	uv run python -m drone_routing.plots

# Mapa de N = 15 con la ruta de compromiso del recocido (Figura 1 de la memoria)
map:
	uv run python -m drone_routing.drawing data/instances/n15.json results/map_n15.png --compromise

# Versión rápida para comprobar que todo funciona (no sobrescribe results/)
quick:
	uv run python -m drone_routing.experiments $(INSTANCES) --replicas 2 --bb-time-limit 5 --out results/quick
	uv run python -m drone_routing.plots results/quick/experiments.json --out results/quick
