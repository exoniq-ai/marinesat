"""Native identity/status exposure; no production visual redesign."""
import json,time
from pathlib import Path
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.application.project import load_project

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'outputs/geo_tracking'

def run():
    app=QApplication.instance() or QApplication([])
    window=MainWindow(OUT/'gui_run');window.show()
    p=load_project(OUT/'turksat5b.msatproj');window.install_project(p)
    window.tabs.setCurrentWidget(window.scientific_page)
    deadline=time.monotonic()+1
    while time.monotonic()<deadline:app.processEvents();time.sleep(.01)
    window.tabs.setCurrentWidget(window.scientific_page);app.processEvents()
    text=window.scientific_composition.toPlainText()
    checks=dict(target='satellite.turksat-5b' in text,synthetic_dynamics='SYNTHETIC executable coupled generic plant' in text,
        hydro='SYNTHETIC exponential oscillators' in text,not_validated='NOT ESTABLISHED' in text,
        read_only=window.scientific_composition.isReadOnly(),
        visible=window.tabs.currentWidget() is window.scientific_page,
        s175_reference='PATH C' in text,
        reference_only_blocked=window.scientific_selectors['HydrodynamicModel'].findData('REFERENCE_ONLY:HydrodynamicModel')>=0)
    window.grab().save(str(OUT/'scientific_composition.png'))
    window.dirty=False;window.close();app.processEvents()
    report=dict(passed=all(checks.values()),checks=checks)
    (OUT/'gui_identity.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report));assert report['passed']

if __name__=='__main__':run()
