"""GEO vs moving-target engineering comparison. Different orbital conditions."""
import json
from pathlib import Path
from marine_sat_sim.experiments.store import atomic_json
try:
    from sgp4_experiment_lib import OUT
except ImportError:
    from examples.sgp4_experiment_lib import OUT

ROOT = Path(__file__).resolve().parents[1]


def _pick(report, keys):
    return {k: report.get(k) for k in keys}


KEYS = ['rms_pointing_error_deg', 'maximum_pointing_error_deg', 'tracking_available_fraction',
        'maximum_los_angular_rate_rad_s', 'maximum_required_az_rate_rad_s', 'maximum_required_el_rate_rad_s',
        'controller_effort_rms_V', 'az_current_rms_A', 'el_current_rms_A', 'az_current_peak_A', 'el_current_peak_A',
        'az_voltage_saturation_fraction', 'el_voltage_saturation_fraction', 'az_speed_limit_fraction',
        'el_speed_limit_fraction', 'visibility_fraction']


def run():
    batch = json.loads((OUT/'batch_report.json').read_text(encoding='utf-8'))
    geo = batch['cases']['nominal_geo']
    moving = batch['cases']['sgp4_moving']
    leo = json.loads((OUT/'leo_pass.json').read_text(encoding='utf-8')) if (OUT/'leo_pass.json').is_file() else {}
    historical = json.loads((ROOT/'outputs/geo_tracking/acceptance.json').read_text(encoding='utf-8'))
    report = dict(
        statement=('Differences result from different orbital/reference conditions '
                   '(nominal GEO slot vs SGP4 LEO). Smaller pointing error does not mean '
                   'a more accurate system.'),
        historical_geo_frozen=dict(rows=historical.get('rows'),
            rms_pointing_error_deg=historical.get('rms_pointing_error_deg'),
            maximum_pointing_error_deg=historical.get('maximum_pointing_error_deg'),
            folder='outputs/geo_tracking', overwritten=False),
        batch_geo=_pick(geo, KEYS),
        batch_sgp4_moving=_pick(moving, KEYS),
        leo_pass=_pick(leo, KEYS) if leo else None,
        not_a_ranking='Do not rank GEO vs LEO accuracy from pointing-error magnitude.')
    atomic_json(OUT/'geo_vs_moving.json', report)
    print(json.dumps(report, indent=2))
    return report


if __name__ == '__main__':
    run()
