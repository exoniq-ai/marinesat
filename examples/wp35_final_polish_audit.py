"""Native final-polish screenshots and actual Qt world-reference validation."""
import sys,time,json,multiprocessing
from pathlib import Path
import numpy as np
from PySide6.QtCore import QObject
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.application.project import load_project
from marine_sat_sim.data.moving_base_report import read_rows
from marine_sat_sim.visualization.service_sequence import tracking_readout

def run(destination):
 out=Path(destination).resolve();out.mkdir(parents=True,exist_ok=False)
 app=QApplication([]);w=MainWindow(out/'runs');w.resize(1540,960);w.show()
 def pump(seconds=.5):
  end=time.monotonic()+seconds;cycles=0
  while time.monotonic()<end or cycles<6:
   app.processEvents();time.sleep(.01);cycles+=1
 def shot(name):
  pump();assert w.grab().save(str(out/(name+'.png')))
 def vector(name):
  node=w.viewport.rootObject().findChild(QObject,name)
  assert node is not None,name
  p=node.property('scenePosition');return np.array([p.x(),p.y(),p.z()])
 checks=[]
 try:
  pump(2);w.tabs.setCurrentIndex(2);w.camera.setCurrentText('ENGINEERING');shot('01_ocean_wide')
  w.camera.setCurrentText('FOLLOW');pump();w.viewport.rootObject().setProperty('distance',39.);shot('02_ocean_closer')
  w.camera.setCurrentText('ANTENNA');w.change_display('radome_visible',False);shot('04_antenna_close');shot('05_dish_feed')
  replay=Path('outputs/wp35_20261022/tracking_26_complete/runs/RUN-20261026-072953-7a5d3f07/results.csv')
  rows=read_rows(replay)
  w.install_project(load_project('outputs/geo_tracking/turksat5b.msatproj'));w.load_replay(replay);w.pause()
  w.camera.setCurrentText('TRACKING');w.change_display('radome_visible',False)
  locked=next(r for r in rows if tracking_readout(r)['locked'])
  unlocked=max(rows,key=lambda r:r['pointing_error_deg'])
  def present(row):
   w.replay.seek(row['time_s']);w.replay_accumulator=row['time_s'];w.last_count=-1
   w.viewport.present(row,w.replay.metadata['wave_components']);pump()
   f=w.viewport.bridge.value
   actual={name:vector(name) for name in ('dishReference','apertureReference','feedReference','normalReference')}
   for name,key in [('dishReference','dish_center_world'),('apertureReference','aperture_world'),('feedReference','feed_world')]:
    np.testing.assert_allclose(actual[name],f[key],atol=3e-5)
   np.testing.assert_allclose(actual['normalReference']-actual['apertureReference'],f['boresight_world_direction'],atol=3e-5)
   np.testing.assert_allclose(f['visual_separation_deg'],row['pointing_error_deg'],atol=2e-6)
   checks.append(dict(time_s=row['time_s'],error_deg=row['pointing_error_deg'],references={k:v.tolist() for k,v in actual.items()},numerical=f['visual_separation_deg']))
  present(unlocked);shot('03_tracking');shot('08_separated');shot('10_out_of_tolerance')
  w.camera.setCurrentText('ANTENNA');pump();w.viewport.rootObject().setProperty('orbitYaw',-105.);w.viewport.rootObject().setProperty('orbitPitch',-35.);w.change_display('boresight_visible',False);pump();w.viewport.rootObject().setProperty('orbitYaw',-105.);w.viewport.rootObject().setProperty('orbitPitch',-35.);shot('06_dish_los');w.change_display('boresight_visible',True);w.change_display('target_visible',False);pump();w.viewport.rootObject().setProperty('orbitYaw',-105.);w.viewport.rootObject().setProperty('orbitPitch',-35.);shot('07_dish_boresight');w.change_display('target_visible',True)
  w.camera.setCurrentText('TRACKING');present(locked);shot('09_geometric_lock')
  for row in rows[::max(1,len(rows)//6)]:present(row)
  (out/'transform_validation.json').write_text(json.dumps(checks,indent=2))
 finally:
  w.dirty=False;w.close();pump()
if __name__=='__main__':multiprocessing.freeze_support();run(sys.argv[1])
