"""Build MARINESAT_REFERENCE_REPLAY JSONL. Visualization only. Not experimental validation."""
from __future__ import annotations
import json
from pathlib import Path
from marine_sat_sim.data.moving_base_report import read_rows
from marine_sat_sim.visualization.unreal_bridge import write_reference_replay

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'outputs/CURRENT_VISUAL_REVIEW/reference_scene.csv'
OUT_REPO = ROOT / 'outputs/NEXT_7_0_UNREAL_REVIEW/MARINESAT_REFERENCE_REPLAY.jsonl'
OUT_D = Path(r'D:\MarineSat_Unreal\Projects\MarineSatVisualizer\Saved\Replay\MARINESAT_REFERENCE_REPLAY.jsonl')


def run():
    rows = read_rows(SRC)
    overrides = dict(
        ocean_hs_m=1.0, ocean_tp_s=7.0, ocean_heading_rad=0.0, visual_seed=17,
        visual_vessel_id='visual.vessel.generic-research-v3',
        visual_antenna_id='visual.antenna.generic-maritime-stabilized-v2',
        experiment_id='MARINESAT_REFERENCE_REPLAY',
    )
    a = write_reference_replay(rows, OUT_REPO, **overrides)
    b = write_reference_replay(rows, OUT_D, **overrides)
    meta = dict(source=str(SRC), repo_replay=a, d_drive_replay=b, rows=len(rows),
                note='Unreal must display these values unchanged. Not a validation experiment.')
    (OUT_REPO.parent / 'replay_meta.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    print(json.dumps(meta, indent=2))
    return meta


if __name__ == '__main__':
    run()
