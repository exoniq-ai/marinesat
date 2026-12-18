"""Scientific Composition identity for SGP4 / constellation. Does not touch geo_tracking."""
import json, time
from pathlib import Path
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.application.project import new_project, load_project, save_project
from marine_sat_sim.application.modular import sgp4_composition, constellation_composition

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'outputs/sgp4_tracking'


def run():
    OUT.mkdir(parents=True, exist_ok=True)
    app = QApplication.instance() or QApplication([])
    window = MainWindow(OUT/'gui_run'); window.show()
    p = new_project(); p.duration_s = 2.; p.asset_composition = sgp4_composition()
    save_project(p, OUT/'iridium105_gui.msatproj')
    window.install_project(load_project(OUT/'iridium105_gui.msatproj'))
    window.tabs.setCurrentWidget(window.scientific_page)
    deadline = time.monotonic()+1
    while time.monotonic() < deadline:
        app.processEvents(); time.sleep(.01)
    text = window.scientific_composition.toPlainText()
    checks = dict(
        sgp4_mode='SYNTHETIC_HYDRO_SGP4_REFERENCE' in text,
        provider='sgp4==2.25' in text,
        identity='satellite.iridium-105' in text,
        teme='TEME' in text,
        not_gcrf='not GCRF' in text or 'NOT_MODELED' in text or 'PEF' in text,
        executable='EXECUTABLE' in text,
        pointing_loss='POINTING_LOSS=UNKNOWN' in text or 'pointing loss UNKNOWN' in text,
        s175_untouched='PATH C' in text,
        constellation_option=window.scientific_selectors['ConstellationDefinition'].findData(
            'constellation.iridium-next-handover-fixture@1.0.0') >= 0)
    p.asset_composition = constellation_composition()
    window.install_project(p)
    window.tabs.setCurrentWidget(window.scientific_page); app.processEvents()
    constellation_text = window.scientific_composition.toPlainText()
    checks['constellation_mode'] = 'KEEP_WHILE_VISIBLE_ELSE_HIGHEST' in constellation_text
    checks['constellation_identity'] = 'constellation.iridium-next-handover-fixture' in constellation_text
    window.grab().save(str(OUT/'scientific_composition_sgp4.png'))
    window.dirty = False; window.close(); app.processEvents()
    report = dict(passed=all(checks.values()), checks=checks)
    (OUT/'gui_identity.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report)); assert report['passed']


if __name__ == '__main__':
    run()
