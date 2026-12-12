# Rutas de drones multiobjetivo

**Actividad 2 · Diseño Avanzado de Algoritmos · UNIPRO**
Autor: Miguel Sánchez Hernández

Planificación de la ruta de reparto de un dron: sale de un almacén central (hub),
visita todos los puntos de entrega una sola vez y vuelve, sin atravesar zonas de
exclusión aérea. Se buscan las rutas que minimizan a la vez la **distancia**, el
**riesgo** al sobrevolar zonas sensibles y el número de **recargas** de batería.
Como los tres objetivos entran en conflicto, el resultado no es una ruta sino un
**frente de Pareto**.

## Los tres enfoques

| Carpeta | Enfoque | Idea principal | Coste |
|---|---|---|---|
| `exact_bb/` | Ramificación y poda | Búsqueda en profundidad con poda por cotas inferiores de distancia, riesgo y recargas | O(N!) en el peor caso, límite de 120 s |
| `geo_heuristic/` | Heurística geométrica | Barrido angular, inserción sobre la envolvente convexa, 2-opt y escalarización con 15 vectores de pesos | O(W·N³), determinista |
| `metaheuristic/` | Recocido simulado | Seis cadenas con pesos distintos, movimientos 2-opt, intercambio y reubicación, archivo de Pareto con crowding | O(N²·\|S\|), 5000 evaluaciones por destino |

Los tres trabajan sobre el mismo grafo: un grafo de visibilidad que esquiva los
polígonos de exclusión (tests de intersección de segmentos y punto en polígono) y
caminos mínimos con Dijkstra entre cada par de puntos. La única dependencia del
programa es `matplotlib`, para las gráficas y los mapas.

## Requisitos

- **[uv](https://docs.astral.sh/uv/)**: gestiona Python y las dependencias. Si no
  tienes Python 3.15, `uv` lo descarga automáticamente en la primera ejecución.
  - macOS / Linux: `curl -LsSf https://astral.sh/uv/install.sh | sh` (o `brew install uv`)
  - Windows (PowerShell): `powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"`
- **make** (opcional): viene incluido en macOS (herramientas de línea de comandos de
  Xcode) y en Linux. En Windows, usa los comandos `uv` equivalentes de la tabla.

## Ejecución (comando único)

Para resolver una instancia con los tres métodos y ver su frente de Pareto:

```bash
git clone https://github.com/kensei-io/drone-routing-pareto.git
cd drone-routing-pareto
uv run drone-routing data/instances/n10.json
```

Para reproducir el estudio completo (tests, experimentos, gráficas y mapa):

```bash
make
```

Los experimentos tardan unos 15 minutos en un MacBook Pro M5, casi todo porque la
ramificación y poda agota su límite de 120 s desde N = 15. Los resultados, las
gráficas y el mapa se guardan en `results/`. El mapa (`make map`) no depende de los
experimentos: ejecuta el recocido por su cuenta en unos segundos.

| Comando | Equivalente sin `make` | Qué hace |
|---|---|---|
| `make` | `make test`, `make experiments`, `make plots` y `make map` | Tests, experimentos completos, gráficas y mapa |
| `make run INSTANCE=data/instances/n15.json` | `uv run drone-routing data/instances/n15.json` | Los tres métodos sobre una instancia (por defecto, `example.json`) |
| `make test` | `uv run pytest` | Solo los tests (59) |
| `make experiments` | `uv run python -m drone_routing.experiments data/instances/n*.json` | Experimentos completos: 5 réplicas por método e instancia |
| `make plots` | `uv run python -m drone_routing.plots` | Rehace las gráficas desde `results/experiments.json`, sin medir (incluida `quality.png`, la versión conjunta de hipervolumen y diversidad que usa la memoria) |
| `make map` | `uv run python -m drone_routing.drawing data/instances/n15.json results/map_n15.png --compromise` | Mapa de N = 15 con la ruta de compromiso del recocido |
| `make quick` | `uv run python -m drone_routing.experiments data/instances/n*.json --replicas 2 --bb-time-limit 5 --out results/quick` | Versión reducida (1 o 2 minutos), en `results/quick/` |
| `make instances` | `uv run python -m drone_routing.generator` | Regenera las instancias de N = 10, 15, 20 y 25 (siempre las mismas) |
| `make lint` | `uv run ruff check .` y `uv run ruff format --check .` | Revisión de estilo del código |

En `make experiments` se pueden cambiar las réplicas y el límite de tiempo, por
ejemplo `make experiments REPLICAS=3 BB_TIME_LIMIT=60`.

## Opciones de la línea de comandos

```bash
uv run drone-routing data/instances/*.json                                   # varias instancias
uv run drone-routing data/instances/n10.json --method metaheuristic --seed 3 # un solo método
uv run drone-routing data/instances/n15.json --time-limit 30                 # límite de la ramificación y poda
uv run drone-routing data/instances/example.json --plot results/rutas        # dibuja la ruta más corta de cada método
```

Los valores de `--method` son `all` (por defecto), `exact_bb`, `geo_heuristic` y
`metaheuristic`. Cada método también se puede ejecutar por separado con
`uv run python -m drone_routing.exact_bb <instancia>` (o `geo_heuristic`,
`metaheuristic`). Todas las órdenes admiten `--help`.

Para dibujar una ruta sobre el mapa:

```bash
uv run python -m drone_routing.drawing data/instances/example.json results/ruta.png --route 1,2,3,4,5,6
uv run python -m drone_routing.drawing data/instances/n15.json results/map_n15.png --compromise
```

Con `--route` se indica el orden de los destinos. Con `--compromise` se ejecuta el
recocido (semilla 0, o la de `--seed`) y se dibuja la ruta de compromiso de su
frente: la más cercana al punto ideal, con los objetivos normalizados entre el
mínimo y el máximo del frente.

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
- `battery`: capacidad de la batería y consumo por km sin viento. Las recargas las
  decide el programa: antes de cada tramo, si al llegar no quedaría energía para
  alcanzar una estación, el dron se desvía por la que menos alarga el tramo.

## Estructura del repositorio

```
drone-routing-pareto/
├── src/drone_routing/
│   ├── __init__.py          Comando drone-routing (ejecución con un solo comando)
│   ├── geometry.py          Orientación, intersección de segmentos, punto en polígono, envolvente convexa
│   ├── instance.py          Lectura y escritura de instancias JSON
│   ├── network.py           Grafo de visibilidad y caminos mínimos (Dijkstra) entre puntos clave
│   ├── evaluation.py        Objetivos de una ruta y política de recarga
│   ├── pareto.py            Dominancia, archivo de Pareto, NSGA-II, hipervolumen y diversidad
│   ├── exact_bb/            Ramificación y poda: bounds.py (cotas) y solver.py
│   ├── geo_heuristic/       Heurística geométrica: construction.py, improve.py (2-opt) y solver.py
│   ├── metaheuristic/       Recocido simulado: moves.py (vecindad) y solver.py
│   ├── generator.py         Generador de instancias reproducibles
│   ├── experiments.py       Medición de tiempo, memoria, hipervolumen y diversidad
│   ├── plots.py             Gráficas de los experimentos
│   ├── drawing.py           Mapas y rutas
│   └── report.py            Formato de los frentes por pantalla
├── tests/                   Un archivo de tests por módulo (59 tests)
├── data/instances/
│   ├── example.json         Mapa pequeño (6 destinos) usado en los tests
│   └── n10.json … n25.json  Instancias de los experimentos
├── results/
│   ├── experiments.json     Todas las mediciones y los frentes obtenidos
│   ├── summary.csv          Resumen por instancia y método
│   ├── time_vs_n.png        Tiempo frente a N (escala logarítmica)
│   ├── hypervolume.png      Hipervolumen de cada técnica
│   ├── diversity.png        Diversidad de cada frente
│   ├── quality.png          Hipervolumen y diversidad juntos (figura de la memoria)
│   ├── fronts.png           Frentes obtenidos, en distancia y riesgo
│   ├── map_n15.png          Mapa de N = 15 con la ruta de compromiso
│   └── example_*.png        Mapa de ejemplo con caminos y una ruta
├── .gitignore               Archivos que Git no sube (.venv, cachés, results/quick/…)
├── .python-version          Versión de Python del proyecto (3.15)
├── Makefile                 Comandos de make
├── pyproject.toml           Configuración del proyecto y dependencias
├── uv.lock                  Versiones exactas de las dependencias
└── README.md                Este documento
```

Cada carpeta de método tiene también un `__main__.py` para ejecutarlo por
separado. Al ejecutar el proyecto se crean además `.venv/` (entorno de Python, lo
crea `uv`) y `results/quick/` (resultados de `make quick`). Ninguna de las dos se
sube al repositorio.

## Metodología experimental

- **Instancias:** mapas de 10 × 10 km con N = 10, 15, 20 y 25 destinos, tres
  polígonos de exclusión, cuatro zonas sensibles, viento y N/5 estaciones de
  recarga. La batería se ajusta para que siempre haga falta recargar. Se generan
  con semilla fija (`make instances`).
- **Réplicas:** 5 por método e instancia. El recocido usa las semillas 0 a 4; los
  otros dos métodos son deterministas. Si la ramificación y poda agota el límite de
  120 s, no se repite, porque todas las réplicas durarían lo mismo.
- **Tiempo:** tiempo de reloj de cada ejecución (`time.perf_counter`), media de
  las réplicas. No incluye la construcción del grafo, que es común a los tres
  métodos (de 5 a 14 ms).
- **Memoria:** pico de memoria reservada (`tracemalloc`), medido en una ejecución
  aparte porque ralentiza el programa y falsearía los tiempos.
- **Calidad:** hipervolumen y diversidad (distancia media entre rutas). Los
  objetivos se normalizan con el ideal y el nadir de todos los frentes de la
  instancia y el punto de referencia es (1,1; 1,1; 1,1), con un máximo de 1,331.

## Resultados

Mediciones en un MacBook Pro M5 con macOS 27.2.1 y Python 3.15. Las filas marcadas
con * son búsquedas cortadas por el límite de 120 s; en el recocido, el
hipervolumen es la media de las cinco semillas ± su desviación.

| N | Método | Tiempo medio (s) | Memoria pico (KiB) | Hipervolumen | Diversidad | Rutas en el frente |
|---:|---|---:|---:|---:|---:|---:|
| 10 | Ramificación y poda | 4,45 | 12,2 | 1,056 | 0,585 | 7 |
| 10 | Heurística geométrica | 0,004 | 19,0 | 0,194 | 0,610 | 3 |
| 10 | Recocido simulado | 1,11 | 7,7 | 1,056 | 0,585 | 7 |
| 15 | Ramificación y poda * | > 120 | 19,4 | 1,132 | 0,330 | 12 |
| 15 | Heurística geométrica | 0,011 | 36,0 | 0,647 | 0,710 | 4 |
| 15 | Recocido simulado | 2,17 | 10,1 | 1,186 ± 0,04 | 0,364 | 10 |
| 20 | Ramificación y poda * | > 120 | 24,1 | 0,396 | 0,436 | 17 |
| 20 | Heurística geométrica | 0,025 | 60,3 | 0,597 | 0,550 | 3 |
| 20 | Recocido simulado | 3,76 | 14,7 | 0,960 ± 0,07 | 0,446 | 21,2 |
| 25 | Ramificación y poda * | > 120 | 30,6 | 0,524 | 0,174 | 6 |
| 25 | Heurística geométrica | 0,040 | 90,6 | 1,155 | 0,769 | 8 |
| 25 | Recocido simulado | 5,87 | 24,3 | 1,163 ± 0,06 | 0,401 | 14,2 |

![Tiempo frente a N](results/time_vs_n.png)
![Hipervolumen](results/hypervolume.png)
![Diversidad](results/diversity.png)
![Frentes obtenidos](results/fronts.png)
![Mapa de N = 15 con la ruta de compromiso](results/map_n15.png)

- **Ramificación y poda:** obtiene el frente exacto con N = 10 (7 rutas en 4,4 s,
  visitando 143 509 nodos de un árbol con 3 628 800 hojas). Desde N = 15 agota los
  120 s; con N = 15 su frente parcial aún es bueno, pero con N = 20 y 25 se queda
  muy por debajo del recocido.
- **Heurística geométrica:** la más rápida (menos de 0,05 s, entre 150 y 250 veces
  menos que el recocido), con una calidad irregular: lejos con N = 10, 15 y 20,
  y casi empatada con el recocido con N = 25. Su diversidad es la más alta porque
  genera rutas extremas (por ejemplo, una de 124 km con ocho recargas en N = 25),
  que estiran el frente pero están lejos del óptimo.
- **Recocido simulado:** encuentra el frente exacto con N = 10 con las cinco
  semillas, en la cuarta parte del tiempo de la ramificación y poda, y obtiene el
  mayor hipervolumen en todas las instancias. Su tiempo crece de forma casi lineal
  (de 1,1 a 5,9 s) porque el presupuesto es proporcional a N.
- **Memoria:** ninguno de los tres supera los 100 KiB.
- **Ruta de compromiso (mapa de N = 15):** de todo el frente del recocido, es la
  más cercana al punto ideal. Recorre 51,98 km con riesgo 8,25 y 2 recargas:
  2,4 km más que la ruta más corta del frente (49,59 km), pero con menos de la
  mitad de su riesgo (20,23), porque da rodeos para esquivar las zonas sensibles.

El hipervolumen se normaliza en cada instancia, así que sirve para comparar
métodos dentro de un mismo N, no entre tamaños distintos. Los datos completos
están en [`results/summary.csv`](results/summary.csv) y
[`results/experiments.json`](results/experiments.json).

## Notas sobre reproducibilidad

- Los **tiempos** dependen de la máquina; las tendencias (exponencial en la
  ramificación y poda, casi lineal en el recocido) se mantienen.
- Los **frentes, el hipervolumen y la diversidad** son deterministas: con las
  mismas instancias y semillas salen idénticos en cada ejecución.
- Para comprobar que todo funciona sin esperar a los experimentos completos:
  `make quick`.
