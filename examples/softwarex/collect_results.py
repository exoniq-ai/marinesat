"""Copy the compact products of the example stores into ``results/<example>/``.

Usage:  python collect_results.py RUNS_DIR [RESULTS_DIR]

``RUNS_DIR`` is the ``--out`` folder given to ``softwarex_examples.py``. For every ``RUNS_DIR/<example>/<experiment id>/``
that holds a ``summary.json`` this copies ``summary.json`` (without the machine-specific ``folder`` entry),
``experiment.json``, ``manifest.json`` and, when present, ``telemetry_50Hz.csv``. Full-rate telemetry
(``results.csv``, 500 Hz) stays in the store; its SHA-256 is recorded in ``summary.json`` for every run.
"""
import json
import shutil
import sys
from pathlib import Path


def collect(runs, results):
    runs, results = Path(runs), Path(results)
    done = []
    found = sorted(runs.glob('*/*/summary.json'))
    repeated = sorted({p.parent.parent.name for p in found if sum(q.parent.parent == p.parent.parent for q in found) > 1})
    if repeated:
        raise SystemExit(f'more than one finished experiment store for {repeated}: keep one per example folder')
    for summary_path in found:
        store = summary_path.parent
        target = results / store.parent.name
        target.mkdir(parents=True, exist_ok=True)
        summary = json.loads(summary_path.read_text(encoding='utf-8'))
        summary.pop('folder', None)
        (target / 'summary.json').write_text(json.dumps(summary, indent=1, allow_nan=False), encoding='utf-8')
        for name in ('experiment.json', 'manifest.json', 'telemetry_50Hz.csv'):
            if (store / name).is_file():
                shutil.copyfile(store / name, target / name)
        done.append(target.name)
    return done


if __name__ == '__main__':
    here = Path(__file__).resolve().parent
    print('collected:', ', '.join(collect(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else here / 'results')))
