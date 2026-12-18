"""HIGH-WIND DESIGN ENVELOPE (headless): BASELINE drive versus the selected CANDIDATE drive over wind speeds,
directions, sea + wind combinations and course change. Same target, seeds, initial state, duration per case.
Usage: python -X utf8 examples/drive_design_envelope.py OUT.json [seconds]
"""
import json, math, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from marine_sat_sim.drive_design import apply as da, experiment as ex
from marine_sat_sim.drive_design.demand import envelope

D = math.radians
CANDIDATE = ('reference.kollmorgen.kbms-43x02-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5')
COURSE = dict(type='COURSE CHANGE', initial_heading_rad=D(70.), target_heading_rad=D(110.), rate_rad_s=D(5.), start_s=1.)


def cases(seconds):
    out = []
    for v in (0., 2., 5., 10., 15., 20.):
        out.append(('speed', ex.scenario_spec('MODERATE', v, 225., None, seconds)))
    for d in (0., 30., 45., 90., 135., 180., 225., 270., 315., 359.):
        out.append(('direction', ex.scenario_spec('MODERATE', 20., d, None, seconds)))
    for sea, v in (('CALM', 0.), ('MODERATE', 5.), ('ROUGH', 10.), ('ROUGH', 15.), ('ROUGH', 20.), ('HIGHEST', 15.), ('HIGHEST', 20.)):
        out.append(('sea_wind', ex.scenario_spec(sea, v, 225., None, seconds)))
    for v in (15., 20.):
        out.append(('course_change', ex.scenario_spec('ROUGH', v, 225., dict(COURSE), max(seconds, 5.))))
    return out


def main(out, seconds=3.):
    rec = da.design_record(*CANDIDATE, 1.25, None)
    result = dict(candidate=rec['label'], seconds=seconds, cases=[], refused=[])
    demands = []
    for group, spec in cases(seconds):
        row = dict(group=group, sea=spec['sea'], wind=spec['wind_speed'], from_deg=spec['wind_from_deg'], maneuver=bool(spec.get('maneuver')))
        for name, record in (('baseline', None), ('candidate', rec)):
            t0 = time.perf_counter()
            try:
                rows, project = ex.run_spec(spec, record); ev = ex.evaluate_run(rows, project, record, 1.25)
                t = ev['tracking']
                row[name] = dict(err_rms=round(t['pointing_error_rms_deg'], 3), err_peak=round(t['pointing_error_peak_deg'], 3),
                                 sat=round(t['saturation_fraction'], 3), limit_events=t['travel_limit_events'], i_peak=round(t['current_peak_A'], 2),
                                 az_req=round(ev['demand']['az']['required_peak_Nm'], 1), el_req=round(ev['demand']['el']['required_peak_Nm'], 1),
                                 az_result=ev['evaluation']['az']['result'], el_result=ev['evaluation']['el']['result'], nan=t['nan'], wall=round(time.perf_counter()-t0, 1))
                if name == 'baseline':
                    demands.append(ev['demand'])
            except Exception as exc:
                row[name] = dict(error=repr(exc)[:200])
        result['cases'].append(row); print(json.dumps(row), flush=True)
    try:
        ex.project_for_spec(ex.scenario_spec('MODERATE', 25., 225., None, seconds))
    except Exception as exc:
        result['refused'].append(dict(wind=25., reason=str(exc)[:200]))
    result['baseline_demand_envelope'] = envelope(demands)
    Path(out).write_text(json.dumps(result, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 3.)
