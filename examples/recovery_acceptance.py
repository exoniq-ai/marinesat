"""Real-GUI visual acceptance recovery (measurement + screenshots only).

A wind sensor close-ups (both sensors, front / side / rear-oblique / top-oblique)
B/C ocean: CALM, MODERATE, ROUGH, HIGHEST - wide vessel, sea-level and close-wave shots (live run)
D/E unified component library: real products visible, search, detail cards
F real model-bound gearbox installation: check, install animation, save, close, reopen, verify
G full vessel scene; global attachment audit; frame statistics (4 scenarios)
Usage: python -X utf8 examples/recovery_acceptance.py OUT [section ...]
"""
import json, os, sys, time, multiprocessing
from pathlib import Path

import numpy as np
from PySide6.QtCore import QObject, Qt
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pro_acceptance as pa  # noqa: E402
from motion_acceptance import pump  # noqa: E402
from motion_scenarios import project_for  # noqa: E402


def root(w):
    return w.viewport.rootObject()


def set_view(app, w, camera, yaw=None, pitch=None, distance=None, side=None, settle=1.2):
    r = root(w)
    if side is not None:
        r.setProperty('windFocusSide', float(side))
    w.camera.setCurrentText(camera); pump(app, settle)
    for name, value in (('orbitYaw', yaw), ('orbitPitch', pitch), ('distance', distance)):
        if value is not None:
            r.setProperty(name, float(value))
    pump(app, .9)


def wind(app, w, out, report):
    folder = out/'A_wind'; folder.mkdir()
    w.install_project(project_for('MODERATE_STRAIGHT')); w.tabs.setCurrentIndex(2); pump(app, 1.)
    w.motion.conditions.apply_wind(9., 300.); pump(app, .5)
    shots = []
    set_view(app, w, 'WIND INSTRUMENT', side=0); pa.shot(w, folder/'overview.png'); shots.append('overview')
    for side, name in ((1, 'anemometer'), (-1, 'vane')):
        for label, yaw, pitch, dist in (('front', 0, -6, 1.5), ('side', 90 if side > 0 else -90, -6, 1.5),
                                        ('rear_oblique', 160 if side > 0 else -160, -12, 1.6), ('top_oblique', 45 if side > 0 else -45, -48, 1.7),
                                        ('under_clamp', 120 if side > 0 else -120, 18, 1.2)):
            set_view(app, w, 'WIND INSTRUMENT', yaw, pitch, dist, side, settle=.6)
            pa.shot(w, folder/f'{name}_{label}.png'); shots.append(f'{name}_{label}')
    r = root(w); inst = r.findChild(QObject, 'windInstrument')
    frames, stop = pa.frame_sampler(w, lambda: (pa.prop(inst, 'rotorAngle'), pa.prop(inst, 'vaneAngle'), pa.prop(inst, 'rotorRate')))
    pump(app, 3.); stop()
    ang = np.unwrap(np.radians([f[1] for f in frames]))
    from marine_sat_sim.visualization import wind_instrument as wi
    report['wind'] = dict(shots=shots, hud=w.viewport.bridge.value.get('hud_text', '').split('\n')[0],
                          rotor_rate=frames[-1][3] if frames else None, expected=wi.rotor_rate(9.),
                          rotor_step_deg=dict(median=float(np.degrees(np.median(np.diff(ang)))) if len(ang) > 2 else None,
                                              max=float(np.degrees(np.max(np.diff(ang)))) if len(ang) > 2 else None),
                          frames=len(frames), mount=wi.mount_report())
    set_view(app, w, 'FOLLOW', side=0)


def ocean(app, w, out, report):
    folder = out/'BC_ocean'; folder.mkdir(); rows = {}
    # wide: follow camera · sea_level: 3.5 m above the surface, 36 m from the vessel · close: foam close-up
    # horizon: low camera looking across the sea away from the vessel (far-field wave bodies / silhouettes)
    # orbit_*: moving-camera test, the same low pitch from three other yaw angles (no cherry-picked angle)
    for scenario, views in (('CALM_STRAIGHT', ('wide',)), ('MODERATE_STRAIGHT', ('wide', 'sea_level')),
                            ('ROUGH_STRAIGHT', ('wide', 'sea_level', 'close', 'horizon', 'orbit_a', 'orbit_b', 'orbit_c')),
                            ('HIGHEST_COURSE_CHANGE', ('wide', 'sea_level', 'close', 'horizon', 'orbit_a', 'orbit_b', 'orbit_c'))):
        w.install_project(project_for(scenario)); w.tabs.setCurrentIndex(2); set_view(app, w, 'FOLLOW')
        w.actions['Run'].trigger(); pump(app, 6.)
        for view in views:
            if view == 'wide':
                set_view(app, w, 'FOLLOW')
            elif view == 'sea_level':
                set_view(app, w, 'SEA LEVEL', settle=1.0)
            elif view == 'close':
                set_view(app, w, 'SEA LEVEL', -20, -10, 13, settle=1.0)
            elif view == 'horizon':
                set_view(app, w, 'SEA LEVEL', 150, -2, 70, settle=1.0)
            else:
                yaw = {'orbit_a': 40, 'orbit_b': 110, 'orbit_c': -120}[view]
                set_view(app, w, 'SEA LEVEL', yaw, -4, 30, settle=1.0)
            pa.shot(w, folder/f'{scenario}_{view}.png'); pump(app, .9); pa.shot(w, folder/f'{scenario}_{view}_b.png')
        sea = getattr(w.viewport, 'ocean_sea', {}) or {}
        rows[scenario] = dict(hs=sea.get('hs'), foam_threshold=sea.get('foam_threshold'), chop=sea.get('chop'),
                              whitecap_target=(sea.get('targets') or {}).get('whitecap_fraction'),
                              spray_rate=w.viewport.bridge.value.get('spray_rate'), wake=w.viewport.bridge.value.get('wake_source'))
        if w.controller.state in w.controller.ACTIVE:
            w.controller.stop(); pump(app, 2.5)
        set_view(app, w, 'FOLLOW')
    from marine_sat_sim.application.service import replay_wave_components
    from marine_sat_sim.application.sea_presets import PRESETS
    from marine_sat_sim.visualization.gpu_ocean import wave_table_v2, reference_surface_v2
    hs_check = {}
    for name in ('CALM', 'MODERATE', 'ROUGH', 'HIGHEST'):
        p = PRESETS[name]
        comp = replay_wave_components({'configuration': {'waves': dict(hs_m=p.hs_m, tp_s=p.tp_s, gamma=3.3, bins=128, seed=42,
                                                                         direction_rad=0., omega_min=.2, omega_max=4.)}})
        sea = wave_table_v2(comp); pts = np.array([[0, 0], [25, 10], [-30, -15], [40, -20]], float)
        ys = np.array([reference_surface_v2(pts[:, 0], pts[:, 1], t, sea)[0][:, 1] for t in np.arange(0, 600, .25)])
        hs_check[name] = dict(input_hs=p.hs_m, visual_hs_4std=float(4*ys.std(0).mean()), crest_to_trough_m=float(np.ptp(ys, 0).mean()),
                              peak_wavelength_m=float(sea['lambda_peak_m']))
    report['ocean'] = dict(scenarios=rows, visual_hs=hs_check)


def _cards(catalog):
    return [(catalog.cards.item(n).text(), str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole))) for n in range(catalog.cards.count())]


def library(app, w, out, report):
    folder = out/'DE_library'; folder.mkdir()
    w.install_project(project_for('MODERATE_STRAIGHT')); pump(app, .8)
    w.workspaces.apply('COMPONENT LAB'); pump(app, .8)
    cat = w.integrated_catalog; w.catalog_dock.show(); w.catalog_dock.raise_()
    cat.categories.setCurrentRow(0); cat.search.clear(); pump(app, .6)
    items = _cards(cat)
    w.grab().save(str(folder/'library_all.png'))
    r = dict(default_source=cat.manufacturer.currentText(), compatible_only=cat.compatible.isChecked(), total_cards=len(items),
             real_cards=sum(t.startswith('REAL') for t, _ in items), synthetic_cards=sum(t.startswith('SYNTHETIC') for t, _ in items),
             summary=cat.empty.text(), searches={})
    for query in ('Neugart', 'maxon', 'Kollmorgen', 'Harmonic Drive', 'HEIDENHAIN', 'Renishaw', 'Movella', 'Analog Devices',
                  'LEM', 'Allegro', 'Thies', 'R. M. Young', 'Gill', 'Intellian', 'KVH', 'SAILOR', 'Murata'):
        cat.search.setText(query); pump(app, .25)
        r['searches'][query] = [t.replace('\n', ' | ') for t, _ in _cards(cat)][:6]
    cat.search.setText('Neugart'); pump(app, .3); w.grab().save(str(folder/'search_neugart.png'))
    cat.search.setText('Thies'); cat.categories.setCurrentRow(cat.categories.count()-2); pump(app, .3)
    w.grab().save(str(folder/'search_thies_wind_sensors.png'))
    cat.categories.setCurrentRow(0); cat.search.setText('KBMS-35X01'); pump(app, .3)
    ref = next((n for n in range(cat.cards.count()) if str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)).startswith('ref:')), None)
    if ref is not None:
        cat.cards.setCurrentRow(ref); pump(app, .4)
    w.grab().save(str(folder/'detail_reference_kollmorgen.png'))
    r['reference_card'] = cat.comparison.card.text()[:900]; r['reference_install_enabled'] = cat.comparison.install.isEnabled()
    cat.search.setText('Intellian'); cat.categories.setCurrentRow(6); pump(app, .3)
    ref = next((n for n in range(cat.cards.count()) if str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)).startswith('ref:')), None)
    if ref is not None:
        cat.cards.setCurrentRow(ref); pump(app, .4)
    w.grab().save(str(folder/'detail_dish_intellian.png')); r['dish_card'] = cat.comparison.card.text()[:700]
    cat.categories.setCurrentRow(0); cat.search.setText('PLE080'); pump(app, .3)
    r['ple080_cards_in_all_view'] = [t.replace('\n', ' | ') for t, _ in _cards(cat)]
    card = next((n for n in range(cat.cards.count()) if cat.cards.item(n).data(Qt.ItemDataRole.UserRole) == 'real.reference.neugart.ple080-i-10'), None)
    if card is not None:
        cat.cards.setCurrentRow(card); pump(app, .5)                     # user click: switches the target to the gearbox
    r['target_after_click'] = w.components_workspace.selected_id
    w.grab().save(str(folder/'detail_model_bound_neugart.png'))
    r['bound_card'] = cat.comparison.card.text()[:900]; r['bound_install_enabled'] = cat.comparison.install.isEnabled()
    cat.manufacturer.setCurrentText('Synthetic / research variants'); cat.search.clear(); pump(app, .3)
    r['synthetic_filter_real'] = sum(t.startswith('REAL') for t, _ in _cards(cat))
    w.grab().save(str(folder/'filter_synthetic.png'))
    cat.manufacturer.setCurrentText('Real-world verified'); pump(app, .3)
    r['real_filter_non_real'] = sum(not t.startswith('REAL') for t, _ in _cards(cat))
    w.grab().save(str(folder/'filter_real.png'))
    cat.manufacturer.setCurrentText('All sources'); cat.search.clear(); pump(app, .3)
    report['library'] = r


def install(app, w, out, report):
    folder = out/'F_install'; folder.mkdir()
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.application.project import save_project, load_project
    from marine_sat_sim.visualization.bench_components import component_nodes
    from marine_sat_sim.visualization.attachments import attachment_report
    w.install_project(project_for('MODERATE_STRAIGHT')); w.tabs.setCurrentIndex(2); pump(app, 1.)
    ws = w.components_workspace; w.select_component('gearbox'); ws.select('gearbox'); pump(app, .3)
    d = ws.catalog.definitions['real.reference.neugart.ple080-i-10']; ws.choose_candidate(d.id); pump(app, .3)
    from marine_sat_sim.components.bench import compatibility
    a = assembly_for(w.project); slot = a.slots[a.instances['gearbox'].slot_id]
    r = dict(compatibility=compatibility(d, slot).state)
    ws.commit_replacement(d, 'Recovery acceptance: real Neugart PLE080 i=10', False); pump(app, 1.6)
    w.viewport.grabFramebuffer().save(str(folder/'install_animation.png'))
    try:
        w.installation.finish()
    except Exception as exc:
        r['finish_error'] = repr(exc)
    pump(app, 2.)
    w.camera.setCurrentText('Selected Component'); pump(app, 1.5)
    w.viewport.grabFramebuffer().save(str(folder/'installed_gearbox.png')); w.grab().save(str(folder/'installed_window.png'))
    a = assembly_for(w.project); r['installed'] = a.instances['gearbox'].definition_id
    nodes = component_nodes(w.project, [0, 5, 0], 0, 0)
    audit = attachment_report(nodes); r['attachment_failed'] = [x for x in audit if not x['passed']]; r['attachment_checks'] = len(audit)
    path = out/'installed_real_gearbox.json'; save_project(w.project, path); r['saved'] = str(path)
    report['install'] = r
    return path


def after_reopen(app, w, out, report, path):
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.application.project import load_project
    from marine_sat_sim.parametric.assembly import from_project, compile_configuration
    w.install_project(load_project(path), path); w.tabs.setCurrentIndex(2); pump(app, 1.5)
    a = assembly_for(w.project); d = a.definitions[a.instances['gearbox'].definition_id]
    config = from_project(w.project); compile_configuration(config)
    w.select_component('gearbox'); w.camera.setCurrentText('Selected Component'); pump(app, 1.5)
    w.viewport.grabFramebuffer().save(str(out/'F_install'/'after_reopen.png'))
    report['install']['after_reopen'] = dict(definition=d.id, ratio=config.components['az_gearbox'].parameter_set.values()['ratio'],
                                             source=d.provenance.source_url_or_reference, compiled=True)


def vessel(app, w, out, report):
    folder = out/'G_vessel'; folder.mkdir()
    w.install_project(project_for('ROUGH_STRAIGHT')); w.tabs.setCurrentIndex(2)
    for name, cam in (('follow', 'FOLLOW'), ('stern', 'STERN'), ('bow', 'BOW')):
        set_view(app, w, cam); pa.shot(w, folder/f'{name}.png')
    w.grab().save(str(folder/'window.png'))


def perf(app, w, out, report):
    import time as _t
    cat = w.integrated_catalog; calls = []; original = cat.refresh

    def counted(*a, **k):
        t0 = _t.perf_counter(); r = original(*a, **k); calls.append(1e3*(_t.perf_counter()-t0)); return r
    cat.refresh = counted
    try:
        w.components_workspace.view_changed.disconnect(original)
    except Exception:
        pass
    w.components_workspace.view_changed.connect(counted)
    # Diagnostic: COMPONENT LAB workspace (catalog dock visible) during a live run.
    w.workspaces.apply('COMPONENT LAB'); pa.LIVE.clear(); pa.LIVE.update({'CALM_STRAIGHT': 'FOLLOW'})
    w.tabs.setCurrentIndex(2); sub = {}; pa.live(app, w, out/'lab', sub, 10.)
    report['perf_component_lab'] = dict(scenarios=sub.get('scenarios'), catalog_refresh_calls=len(calls),
                                        catalog_refresh_ms_mean=(sum(calls)/len(calls)) if calls else None)
    calls.clear()
    w.workspaces.apply('SIMULATION')
    pa.LIVE.clear(); pa.LIVE.update({'CALM_STRAIGHT': 'FOLLOW', 'ROUGH_STRAIGHT': 'FOLLOW', 'HIGHEST_COURSE_CHANGE': 'FOLLOW',
                                     'ROUGH_COURSE_CHANGE': 'ANTENNA TRACKING'})
    pa.live(app, w, out, report, 14.)
    report['perf_catalog_refresh_calls_simulation'] = len(calls)


def main(out, sections):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    app = QApplication.instance() or QApplication([])
    report = dict(sections=sections); path = out/'recovery_acceptance.json'
    w = pa.make_window(out); pump(app, 2.); saved = None
    try:
        for name, fn in (('wind', wind), ('ocean', ocean), ('library', library), ('install', install), ('vessel', vessel), ('perf', perf)):
            if name not in sections:
                continue
            t = time.perf_counter()
            try:
                result = fn(app, w, out, report)
                if name == 'install':
                    saved = result
            except Exception:
                import traceback; report[name+'_error'] = traceback.format_exc()
            report.setdefault('section_s', {})[name] = time.perf_counter() - t
            report.setdefault('ui_errors_after', {})[name] = w.motion.feedback.errors
            path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')
        if saved is not None:
            pa.close(app, w); w = pa.make_window(out); pump(app, 2.)
            try:
                after_reopen(app, w, out, report, saved)
            except Exception:
                import traceback; report['reopen_error'] = traceback.format_exc()
    finally:
        pa.close(app, w)
        path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1], sys.argv[2:] or ['wind', 'ocean', 'library', 'install', 'vessel', 'perf'])
