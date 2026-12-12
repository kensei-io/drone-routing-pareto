# Rutas de drones multiobjetivo

**Actividad 2 · Diseño Avanzado de Algoritmos · UNIPRO**
Autor: Miguel Sánchez Hernández

Planificación de la ruta de reparto de un dron: sale de un almacén central, visita
todos los puntos de entrega una sola vez y vuelve, sin atravesar zonas prohibidas.
Se buscan rutas que minimicen a la vez la **distancia**, el **riesgo** al sobrevolar
zonas sensibles y el número de **recargas** de batería.

Se comparan tres enfoques: ramificación y poda (`exact_bb/`), una heurística
geométrica (`geo_heuristic/`) y recocido simulado (`metaheuristic/`).

## Requisitos

- [uv](https://docs.astral.sh/uv/) (instala Python 3.15 y las dependencias)
- `make` para los atajos (opcional)

## Uso

Los tres métodos sobre una o varias instancias, con su frente de Pareto:

```bash
uv run drone-routing data/instances/n10.json
uv run drone-routing data/instances/n10.json --method metaheuristic --seed 3
uv run drone-routing data/instances/example.json --plot results/rutas
```

`--plot` dibuja la ruta más corta del frente de cada método. Con `--time-limit`
se cambia el límite de la ramificación y poda (120 s por defecto).

Atajos del `Makefile`:

| Orden | Qué hace |
|---|---|
| `make run INSTANCE=...` | Ejecuta los tres métodos sobre una instancia |
| `make instances` | Regenera las instancias de N = 10, 15, 20 y 25 |
| `make experiments` | 5 réplicas por método e instancia; guarda `results/experiments.json` y `results/summary.csv` |
| `make plots` | Gráficas a partir de `results/experiments.json` |
| `make quick` | Experimentos reducidos en `results/quick/` para comprobar que todo funciona |
| `make test` | Tests |

`make experiments` tarda unos minutos, porque desde N = 15 la ramificación y poda
agota su límite de tiempo.

## Formato de las instancias

```json
{
  "name": "example",
  "hub": [1.0, 1.0],
  "destinations": [[2.0, 8.0], [5.0, 9.0]],
  "stations": [[9.5, 6.0]],
  "no_fly": [[[4.0, 4.0], [6.5, 3.8], [7.0, 6.0], [4.5, 6.5]]],
  "sensitive": [{"center": [4.5, 2.2], "radius": 1.0, "risk": 3.0}],
  "wind": [0.2, -0.1],
  "battery": {"capacity": 25.0, "consumption_per_km": 1.0}
}
```

- Coordenadas en km. Los puntos se numeran así: 0 es el hub, 1..N los destinos
  y después las estaciones de recarga.
- `no_fly`: polígonos que el dron no puede cruzar.
- `sensitive`: círculos; el riesgo de una ruta es la suma de los km recorridos
  dentro de cada uno por su `risk`.
- `wind`: el consumo de un tramo se multiplica por (1 - d·w), con d la dirección
  del tramo. Con viento a favor se gasta menos.

En `data/instances/` están `example.json`, el mapa pequeño usado en los tests,
y `n10.json` a `n25.json`, generadas con `make instances` (semilla fija).

## Estructura

```
src/drone_routing/
├── geometry.py        Primitivas geométricas: intersección, punto en polígono, envolvente
├── instance.py        Lectura y escritura de instancias
├── network.py         Grafo de visibilidad y caminos mínimos entre puntos clave
├── evaluation.py      Objetivos de una ruta y política de recarga
├── pareto.py          Dominancia, archivo, hipervolumen y diversidad
├── exact_bb/          Ramificación y poda con cotas inferiores
├── geo_heuristic/     Barrido angular, inserción sobre la envolvente y 2-opt
├── metaheuristic/     Recocido simulado multiobjetivo
├── generator.py       Generador de instancias
├── experiments.py     Medición de tiempo, memoria y calidad
├── plots.py           Gráficas de los experimentos
└── drawing.py         Mapas y rutas
```

## Resultados

`results/` contiene los datos de `make experiments` y las gráficas: tiempo frente
a N (escala logarítmica), hipervolumen, diversidad y frentes obtenidos.

## Tests

```bash
uv run pytest
```
