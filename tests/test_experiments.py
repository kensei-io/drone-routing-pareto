"""Tests de los experimentos y las gráficas (versión muy reducida)."""

import json
from pathlib import Path

from drone_routing.experiments import METHOD_NAMES, run_experiments, write_summary
from drone_routing.plots import main as plots_main

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"


def test_experiments_and_plots(tmp_path, monkeypatch):
    results = run_experiments([EXAMPLE], replicas=2, bb_time_limit=5)
    entry = results["instances"][0]
    assert set(entry["methods"]) == set(METHOD_NAMES)
    for m in entry["methods"].values():
        assert m["time_mean"] > 0 and m["peak_kib"] > 0
        assert 0 <= m["hypervolume_mean"] <= 1.1**3
    # En el ejemplo, el exacto y el recocido dan el mismo frente.
    hv = {k: m["hypervolume_mean"] for k, m in entry["methods"].items()}
    assert abs(hv["exact_bb"] - hv["metaheuristic"]) < 1e-9

    write_summary(results, tmp_path / "summary.csv")
    data = tmp_path / "experiments.json"
    data.write_text(json.dumps(results))
    monkeypatch.setattr("sys.argv", ["plots", str(data), "--out", str(tmp_path)])
    plots_main()
    for name in ("time_vs_n", "hypervolume", "diversity", "quality", "fronts"):
        assert (tmp_path / f"{name}.png").stat().st_size > 0
