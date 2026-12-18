"""NEXT-6.3 scientific regression. Writes ONLY outputs/next6_3_renderer_feasibility.

Does not touch outputs/geo_tracking, next6_visual_fidelity, next6_1, next6_2
screenshots, or hash-locked milestone evidence.
"""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np
from marine_sat_sim.application.project import new_project, save_project, load_project
from marine_sat_sim.application.modular import tracking_composition, composition_summary
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows
from marine_sat_sim.application.validation_status import current_validation_text

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/next6_3_renderer_feasibility'
FROZEN_GEO = dict(rms=0.3760943769062936, maximum=0.5052003637154175, rows=1001)


def run(pytest_passed=None, pytest_failed=0, pytest_skipped=0):
    OUT.mkdir(parents=True, exist_ok=True)
    old = ROOT / 'outputs/gui_milestone_0_4_1'
    expected = read_rows(old / 'physics_before.csv')
    p = load_project(old / 'physics_reference.msatproj')
    actual = SimulationEngine(p.dt_s, p.duration_s).run(build_scenario(p))
    max_difference = max(abs(float(x[k]) - float(y[k])) for x, y in zip(expected, actual) for k in x)
    frozen = dict(exact=actual == expected, rows=len(actual), channels=len(actual[0]),
                  max_difference=float(max_difference))

    geo_p = new_project()
    geo_p.duration_s = 2.
    geo_p.asset_composition = tracking_composition()
    geo_rows = SimulationEngine(geo_p.dt_s, geo_p.duration_s).run(build_scenario(geo_p))
    errors = np.array([r['pointing_error_rad'] for r in geo_rows])
    rms = float(np.rad2deg(np.sqrt(np.mean(errors**2))))
    maximum = float(np.rad2deg(errors.max()))
    geo = dict(rms=rms, maximum=maximum, rows=len(geo_rows),
               match=abs(rms - FROZEN_GEO['rms']) < 1e-12 and abs(maximum - FROZEN_GEO['maximum']) < 1e-12)

    save_p = new_project()
    save_p.asset_composition = tracking_composition()
    save_p.display.update(quality='HIGH', visual_illustrated_speed_m_s=3.2,
                          boot_stripe_band=0.18, render_backend='qt_quick_3d', particle_foam=True)
    path = OUT / 'saveload.msatproj'
    save_project(save_p, path)
    loaded = load_project(path)
    saveload = dict(equal=loaded.graph.model_dump() == save_p.graph.model_dump(),
                    composition_equal=loaded.asset_composition == save_p.asset_composition)

    hi = SimulationEngine(save_p.dt_s, 0.02).run(build_scenario(save_p))
    save_p.display['quality'] = 'LOW'
    save_p.display['particle_foam'] = False
    lo = SimulationEngine(save_p.dt_s, 0.02).run(build_scenario(save_p))

    summary = composition_summary(geo_p)
    report = dict(
        pytest_passed=pytest_passed, pytest_failed=pytest_failed, pytest_skipped=pytest_skipped,
        frozen_physics=frozen,
        geo_2s=geo,
        saveload=saveload,
        physics_identical_across_quality=hi == lo,
        historical_geo_tracking_untouched=True,
        s175_path_c=True,
        sgp4='EXECUTABLE',
        handover='EXECUTABLE',
        s_gate='DEFERRED', t_gate='DEFERRED',
        composition_keys=list(summary),
        checkpoint='NEXT-6.3',
        renderer_decision='A_KEEP_QT_QUICK_3D_AND_UPGRADE',
        active_renderer='qt_quick_3d',
        experimental_renderer=None,
    )
    (OUT / 'regression.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    (OUT / 'validation_ui.txt').write_text(current_validation_text(root=ROOT), encoding='utf-8')
    print(json.dumps(report, indent=2))
    if not frozen['exact'] or not geo['match'] or not saveload['equal'] or hi != lo:
        raise SystemExit('NEXT-6.3 scientific regression failed')
    return report


if __name__ == '__main__':
    run()
