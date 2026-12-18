"""CSV replay of real saved rows. No invented missing truth channels.

provenance_check(manifest=None): the recorded software version / source tree hash (run metadata, else the run's manifest side file) against the
running program (application/provenance.replay_check): SAME SOURCE AS RECORDING, SOURCE CHANGED SINCE RECORDING, VERSION UNKNOWN (record predates
provenance) or SOURCE NOT COMPARABLE. A warning only: a replay of saved rows is never refused for it."""
import csv
import json
from pathlib import Path
import numpy as np

REQUIRED=('time_s','vessel_surge_m','vessel_sway_m','vessel_heave_m','vessel_roll_rad','vessel_pitch_rad','vessel_yaw_rad',
          'antenna_azimuth_rad','antenna_elevation_rad','target_azimuth_rad','target_elevation_rad',
          'az_motor_current_A','el_motor_current_A','pointing_error_deg')


class Replay:
    def __init__(self,rows,metadata=None):
        if not rows or any(key not in rows[0] for key in REQUIRED): raise ValueError('Replay requires complete 0.3/0.4 truth channels')
        self.rows=rows; self.metadata=metadata or {}; self.times=np.array([r['time_s'] for r in rows])
        if not all(np.isfinite(float(v)) for r in rows for v in r.values()): raise ValueError('Replay contains nonfinite values')
        if self.times[0]<0 or np.any(np.diff(self.times)<=0): raise ValueError('Replay times must be strictly increasing')
        self.position=0; self.playing=False
    @classmethod
    def load(cls,path):
        path=Path(path)
        with path.open(encoding='utf-8',newline='') as stream:
            rows=[{k:(v=='True' if v in ('True','False') else float(v)) for k,v in row.items()} for row in csv.DictReader(stream)]
        sidecar=path.with_suffix('.metadata.json')
        if not sidecar.exists(): sidecar=path.parent/'metadata.json'
        metadata=json.loads(sidecar.read_text(encoding='utf-8')) if sidecar.exists() else {}
        return cls(rows,metadata)
    def provenance_check(self,manifest=None):
        from marine_sat_sim.application.provenance import replay_check
        return replay_check(self.metadata,manifest)
    def seek(self,time_s):
        if not np.isfinite(time_s): raise ValueError('Invalid replay time')
        self.position=int(np.clip(np.searchsorted(self.times,time_s,side='right')-1,0,len(self.times)-1))
        return self.rows[self.position]  # exact sample/zero-order hold, no unmarked interpolation
    def advance(self,wall_dt,speed=1.):
        if self.playing:
            row=self.seek(self.times[self.position]+wall_dt*speed)
            if self.position==len(self.times)-1: self.playing=False
            return row
        return self.rows[self.position]
