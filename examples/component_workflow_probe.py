"""Real-GUI action-path probe: component workflow + panel resizing driven by synthetic mouse events.

No hidden workspace methods are called for the user actions: cards, categories, buttons and
dock separators receive QTest mouse events exactly where a user would click/drag.
Usage: python -X utf8 examples/component_workflow_probe.py OUT [install]
"""
import json, os, sys, time, multiprocessing
from pathlib import Path

from PySide6.QtCore import Qt, QPoint, QTimer
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QDialog, QDialogButtonBox, QPushButton, QCheckBox, QLabel

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pro_acceptance as pa  # noqa: E402
from motion_acceptance import pump  # noqa: E402
from motion_scenarios import project_for  # noqa: E402

CONTROLS = ('pin', 'compare', 'check', 'install', 'undo', 'redo', 'cancel', 'experiment')


def controls(cat):
    c = cat.comparison
    widgets = dict(pin=getattr(cat, 'pin_button', None), compare=cat.compare_candidates, check=c.check, install=c.install,
                   undo=c.undo_button, redo=c.redo_button, cancel=getattr(c, 'cancel_button', None), experiment=c.experiment)
    out = {}
    for name, widget in widgets.items():
        if widget is None:
            out[name] = None
        else:
            out[name] = dict(enabled=widget.isEnabled(), tip=widget.toolTip()[:140])
    out['pane_enabled'] = c.isEnabled()
    out['state'] = getattr(cat, 'state_name', lambda: 'n/a')()
    out['state_text'] = getattr(getattr(cat, 'state_label', None), 'text', lambda: '')()[:200]
    return out


def card_row(cat, key):
    for n in range(cat.cards.count()):
        if str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) == key:
            return n
    return None


def click_card(app, cat, key):
    row = card_row(cat, key)
    if row is None:
        return False
    item = cat.cards.item(row); cat.cards.scrollToItem(item); pump(app, .2)
    rect = cat.cards.visualItemRect(item)
    QTest.mouseClick(cat.cards.viewport(), Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, rect.center())
    pump(app, .5)
    return True


def click_category(app, cat, text):
    for n in range(cat.categories.count()):
        if cat.categories.item(n).text() == text:
            rect = cat.categories.visualItemRect(cat.categories.item(n))
            QTest.mouseClick(cat.categories.viewport(), Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, rect.center())
            pump(app, .5); return True
    return False


def click(app, widget, settle=.4):
    QTest.mouseClick(widget, Qt.MouseButton.LeftButton)
    pump(app, settle)


def current_card(cat):
    item = cat.cards.currentItem()
    return str(item.data(Qt.ItemDataRole.UserRole)) if item else None


def snapshot(w, cat, label):
    ws = w.components_workspace
    return dict(label=label, target=ws.selected_id, candidate=ws.candidate_id, current_card=current_card(cat),
                reference=cat.reference_id, controls=controls(cat))


def accept_modal_later(app, log):
    """A user pressing INSTALL COMPONENT in the modal replacement dialog."""
    def go():
        dialog = QApplication.activeModalWidget()
        if isinstance(dialog, QDialog):
            ack = dialog.findChild(QCheckBox)
            if ack is not None and not ack.isChecked():
                ack.setChecked(True)
            box = dialog.findChild(QDialogButtonBox)
            ok = box.button(QDialogButtonBox.StandardButton.Ok) if box else None
            log.append(dict(dialog=dialog.windowTitle(), ok_enabled=bool(ok and ok.isEnabled())))
            if ok is not None and ok.isEnabled():
                QTest.mouseClick(ok, Qt.MouseButton.LeftButton)
            else:
                dialog.reject()
        else:
            log.append(dict(dialog=None))
    QTimer.singleShot(700, go)


def install_flow(app, w, cat, out, name, log):
    """INSTALL button -> modal dialog -> animation -> Skip/Finish; all via mouse."""
    c = cat.comparison; r = dict(name=name, install_enabled_before=c.install.isEnabled())
    if not c.install.isEnabled():
        return r
    accept_modal_later(app, log)
    click(app, c.install, 1.2)
    r['dialog'] = log[-1] if log else None
    r['installing'] = w.installation.active
    pump(app, 1.5)
    w.grab().save(str(out/f'{name}_installing.png'))
    r['controls_during'] = controls(cat)
    if w.installation.active:
        click(app, w.installation.buttons['Skip / Finish'], 1.5)
    r['installing_after_finish'] = w.installation.active
    r['status'] = w.installation.status.text()[:160]
    from marine_sat_sim.components.catalog import assembly_for
    a = assembly_for(w.project); r['installed'] = {k: i.definition_id for k, i in a.instances.items()}
    w.camera.setCurrentText('Selected Component'); pump(app, 1.2)
    w.viewport.grabFramebuffer().save(str(out/f'{name}_3d.png'))
    w.grab().save(str(out/f'{name}_window.png'))
    r['controls_after'] = controls(cat)
    return r


def workflow(app, w, out, report, do_install):
    folder = out/'workflow'; folder.mkdir()
    steps = []; log = []
    w.install_project(project_for('MODERATE_STRAIGHT')); pump(app, .8)
    w.workspaces.apply('COMPONENT LAB'); pump(app, .8)
    cat = w.integrated_catalog; w.catalog_dock.show(); w.catalog_dock.raise_(); pump(app, .5)
    click_category(app, cat, 'All components'); cat.search.clear(); pump(app, .5)
    steps.append(snapshot(w, cat, 'start: COMPONENT LAB, All components'))
    w.grab().save(str(folder/'01_start.png'))
    # A user clicks the Neugart model-bound card in the All view (target currently the AZ motor).
    ok = click_card(app, cat, 'real.reference.neugart.ple080-i-10')
    steps.append(snapshot(w, cat, f'click Neugart PLE080 i=10 card in All view (found={ok})'))
    w.grab().save(str(folder/'02_click_neugart_all_view.png'))
    # Gearboxes category by mouse, then the card again.
    click_category(app, cat, 'Gearboxes')
    steps.append(snapshot(w, cat, 'click Gearboxes category'))
    ok = click_card(app, cat, 'real.reference.neugart.ple080-i-10')
    steps.append(snapshot(w, cat, f'click Neugart card in Gearboxes (found={ok})'))
    w.grab().save(str(folder/'03_gearbox_neugart_selected.png'))
    # CHECK COMPATIBILITY opens a message box: close it from a timer.
    def close_box():
        box = QApplication.activeModalWidget()
        if box is not None:
            log.append(dict(message_box=box.windowTitle(), text=getattr(box, 'text', lambda: '')()[:300])); box.close()
    QTimer.singleShot(600, close_box); click(app, cat.comparison.check, 1.2)
    steps.append(snapshot(w, cat, 'CHECK COMPATIBILITY'))
    # A reference-only card, then back to the model-bound card.
    ref_key = next((str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count())
                    if str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)).startswith('ref:')), None)
    if ref_key:
        click_card(app, cat, ref_key); steps.append(snapshot(w, cat, 'click reference-only card '+ref_key))
        w.grab().save(str(folder/'04_reference_selected.png'))
    click_card(app, cat, 'real.reference.neugart.ple080-i-10')
    steps.append(snapshot(w, cat, 'click Neugart card again after reference'))
    report['workflow_steps'] = steps; report['dialogs'] = log
    if not do_install:
        return
    installs = []
    installs.append(install_flow(app, w, cat, folder, 'neugart', log))
    # Synthetic gearbox restore through the same path.
    click_category(app, cat, 'Gearboxes'); pump(app, .3)
    synthetic = next((str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count())
                      if str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)).startswith('generic.gearbox')), None)
    steps.append(dict(synthetic_candidate=synthetic))
    if synthetic:
        click_card(app, cat, synthetic); steps.append(snapshot(w, cat, 'click synthetic gearbox '+synthetic))
        installs.append(install_flow(app, w, cat, folder, 'synthetic_restore', log))
    report['installs'] = installs
    # Save / close / reopen.
    from marine_sat_sim.application.project import save_project, load_project
    from marine_sat_sim.components.catalog import assembly_for
    path = out/'probe_project.json'; save_project(w.project, path)
    report['saved_gearbox'] = assembly_for(w.project).instances['gearbox'].definition_id
    report['reopen_path'] = str(path)


def family_matrix(app, w, out, report):
    cat = w.integrated_catalog; ws = w.components_workspace; rows = {}
    folder = out/'families'; folder.mkdir()
    for family, category in (('az_motor', 'Motors'), ('el_motor', 'Motors'), ('gearbox', 'Gearboxes'), ('encoder', 'Encoders'),
                             ('imu', 'IMU / Inertial'), ('current_sensor', 'Current sensors')):
        index = cat.target.findData(family)
        if index < 0:
            rows[family] = 'no target entry'; continue
        cat.target.setCurrentIndex(index); pump(app, .5)          # user picks the target in the combo
        click_category(app, cat, category)
        keys = [str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count())]
        texts = [cat.cards.item(n).text().split('\n')[0] for n in range(cat.cards.count())]
        installed_key = next((k for k, t in zip(keys, [cat.cards.item(n).text() for n in range(cat.cards.count())]) if 'INSTALLED' in t), None)
        picks = dict(installed=installed_key,
                     synthetic=next((k for k in keys if k.startswith('generic.') and k != installed_key), None),
                     real_bound=next((k for k in keys if k.startswith('real.')), None),
                     reference=next((k for k in keys if k.startswith('ref:')), None))
        result = dict(target=ws.selected_id, cards=len(keys), kinds=texts[:3], picks=picks, states={})
        for kind, key in picks.items():
            if not key:
                continue
            click_card(app, cat, key)
            result['states'][kind] = dict(candidate=ws.candidate_id, current=current_card(cat), reference=cat.reference_id, controls=controls(cat))
        # incompatible: uncheck Compatible only and look for an INCOMPATIBLE executable card
        cat.compatible.setChecked(False); pump(app, .5)
        inc = next((str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count()) if 'INCOMPATIBLE' in cat.cards.item(n).text()), None)
        if inc:
            click_card(app, cat, inc)
            result['states']['incompatible'] = dict(candidate=ws.candidate_id, key=inc, controls=controls(cat))
        cat.compatible.setChecked(True); pump(app, .3)
        w.grab().save(str(folder/f'{family}.png'))
        rows[family] = result
    report['families'] = rows


def click_tree_item(app, w, identity):
    """SYSTEM / ASSEMBLY tree click, as a user selects a component."""
    w.left_tabs.setCurrentWidget(w.assembly_tree); pump(app, .2)
    item = w.assembly_items.get(identity)
    if item is None:
        return False
    w.assembly_tree.scrollToItem(item); pump(app, .1)
    rect = w.assembly_tree.visualItemRect(item)
    QTest.mouseClick(w.assembly_tree.viewport(), Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, rect.center())
    pump(app, .5); return True


def inspector_button(w, name):
    return w.inspector.findChild(QPushButton, name)


def change_component_path(app, w, out, report, families=('az_motor', 'el_motor', 'gearbox', 'encoder', 'imu', 'current_sensor', 'antenna')):
    """Section 2/49: 3D-side component select (assembly tree) -> CHANGE COMPONENT -> catalog -> candidate ->
    CHECK -> INSTALL -> dialog -> animation -> commit -> inspector / 3D / assembly verification. Real mouse path."""
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.visualization.bench_components import component_nodes
    folder = out/'change_component'; folder.mkdir(); log = []; rows = {}
    w.install_project(project_for('MODERATE_STRAIGHT')); pump(app, .8)
    w.workspaces.apply('SIMULATION'); w.tabs.setCurrentIndex(2); pump(app, .8)
    cat = w.integrated_catalog
    for family in families:
        r = dict(steps=[])
        try:
            r['tree_click'] = click_tree_item(app, w, family)
            r['selected_after_tree'] = w.project.display.get('selected_component_identity')
            button = inspector_button(w, 'change_component')
            r['change_button'] = bool(button and button.isEnabled())
            if button is None:
                rows[family] = r; continue
            click(app, button, .8)
            r['catalog_visible'] = cat.isVisible() and w.catalog_dock.isVisible()
            r['target'] = w.components_workspace.selected_id; r['category'] = cat.categories.currentItem().data(Qt.ItemDataRole.UserRole)
            r['source_filter'] = cat.manufacturer.currentText(); r['state'] = cat.state_name()
            keys = [str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count())]
            texts = [cat.cards.item(n).text() for n in range(cat.cards.count())]
            r['candidates'] = keys
            w.grab().save(str(folder/f'{family}_01_catalog.png'))
            a = assembly_for(w.project); installed = a.instances[family].definition_id
            pick = next((k for k in keys if k.startswith('real.')), None) or next((k for k in keys if k != installed and not k.startswith('ref:')), None)
            r['pick'] = pick
            if not pick:
                rows[family] = r; continue
            click_card(app, cat, pick)
            r['candidate'] = w.components_workspace.candidate_id; r['state_after_pick'] = cat.state_name(); r['install_enabled'] = cat.comparison.install.isEnabled()
            def close_box():
                box = QApplication.activeModalWidget()
                if box is not None:
                    log.append(dict(family=family, box=box.windowTitle(), text=getattr(box, 'text', lambda: '')()[:200])); box.close()
            QTimer.singleShot(600, close_box); click(app, cat.comparison.check, 1.2)
            r['check'] = log[-1]['text'].split('\n')[0] if log and log[-1].get('family') == family else None
            w.grab().save(str(folder/f'{family}_02_candidate.png'))
            before_nodes = {n['instanceId']: n['definitionId'] for n in component_nodes(w.project, [0, 5, 0], 0, 0)}
            accept_modal_later(app, log); click(app, cat.comparison.install, 1.2)
            r['installing'] = w.installation.active; pump(app, 1.2)
            w.grab().save(str(folder/f'{family}_03_installing.png'))
            if w.installation.active:
                click(app, w.installation.buttons['Skip / Finish'], 1.5)
            a = assembly_for(w.project); r['installed_after'] = a.instances[family].definition_id
            r['commit'] = r['installed_after'] == pick
            nodes = {n['instanceId']: n['definitionId'] for n in component_nodes(w.project, [0, 5, 0], 0, 0)}
            r['scene_node_updated'] = nodes.get(family) == pick and before_nodes.get(family) != pick
            r['inspector_shows'] = (w.inspector.widget().findChild(QLabel, 'componentIdentity') or QLabel()).text()[:120]
            r['status'] = w.installation.status.text()[:120]
            w.camera.setCurrentText('Selected Component'); pump(app, 1.)
            w.viewport.grabFramebuffer().save(str(folder/f'{family}_04_installed_3d.png'))
            w.grab().save(str(folder/f'{family}_05_installed_window.png'))
            from marine_sat_sim.parametric.assembly import from_project, compile_configuration
            config = from_project(w.project); compile_configuration(config)
            bound = [c.id for c in config.components.values()]
            r['model_binding'] = pick in bound
        except Exception:
            import traceback; r['error'] = traceback.format_exc()[-600:]
        rows[family] = r
    report['change_component'] = rows; report['change_dialogs'] = log
    # ROLLBACK: start a second gearbox change and cancel it during the animation.
    try:
        rb = {}
        click_tree_item(app, w, 'gearbox'); click(app, inspector_button(w, 'change_component'), .8)
        a = assembly_for(w.project); before = a.instances['gearbox'].definition_id
        keys = [str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count())]
        other = next((k for k in keys if k != before and not k.startswith('ref:')), None); rb['candidate'] = other
        if other:
            click_card(app, cat, other); accept_modal_later(app, log); click(app, cat.comparison.install, 1.2)
            rb['installing'] = w.installation.active; pump(app, .8)
            w.grab().save(str(folder/'rollback_01_installing.png'))
            click(app, w.installation.buttons['Cancel / Rollback'], 1.)
            rb['active_after_cancel'] = w.installation.active; rb['installed_after_cancel'] = assembly_for(w.project).instances['gearbox'].definition_id
            rb['rollback_ok'] = rb['installed_after_cancel'] == before; rb['state'] = cat.state_name(); rb['status'] = w.installation.status.text()[:100]
            w.grab().save(str(folder/'rollback_02_after_cancel.png'))
        report['rollback'] = rb
    except Exception:
        import traceback; report['rollback_error'] = traceback.format_exc()[-600:]
    # REFERENCE PRODUCT: must not install, must explain; a model-bound product re-activates the workflow.
    try:
        ref = {}
        click_tree_item(app, w, 'az_motor'); click(app, inspector_button(w, 'change_component'), .8)
        cat.manufacturer.setCurrentText('All sources'); pump(app, .4)
        keys = [str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count())]
        refkey = next((k for k in keys if k == 'ref:reference.maxon.608148'), None) or next((k for k in keys if k.startswith('ref:')), None); ref['reference'] = refkey
        if refkey:
            click_card(app, cat, refkey); ref['state'] = cat.state_name(); ref['install_enabled'] = cat.comparison.install.isEnabled()
            ref['reason'] = cat.comparison.install.toolTip()[:300]; card = cat.comparison.card.text()
            ref['card_explains'] = ('Missing executable parameters' in card) or ('Outside the executable model range' in card)
            w.grab().save(str(folder/'reference_01_selected.png'))
        click_tree_item(app, w, 'gearbox'); click(app, inspector_button(w, 'change_component'), .8)
        installed = assembly_for(w.project).instances['gearbox'].definition_id
        keys = [str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(cat.cards.count())]
        bound = next((k for k in keys if k.startswith('real.') and k != installed), None); ref['model_bound'] = bound
        if bound:
            click_card(app, cat, bound); ref['state_after_bound'] = cat.state_name(); ref['install_enabled_after_bound'] = cat.comparison.install.isEnabled()
            w.grab().save(str(folder/'reference_02_model_bound.png'))
        report['reference_test'] = ref
    except Exception:
        import traceback; report['reference_error'] = traceback.format_exc()[-600:]
    from marine_sat_sim.application.project import save_project
    path = out/'change_component_project.json'; save_project(w.project, path)
    report['saved_assembly'] = {k: i.definition_id for k, i in assembly_for(w.project).instances.items()}
    report['reopen_path2'] = str(path)


def drag(app, w, start, end, steps=8):
    QTest.mousePress(w, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, start)
    for k in range(1, steps+1):
        p = QPoint(int(start.x()+(end.x()-start.x())*k/steps), int(start.y()+(end.y()-start.y())*k/steps))
        QTest.mouseMove(w, p, 25); app.processEvents()
    QTest.mouseRelease(w, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, end)
    pump(app, .5)


def separators(app, w, out, report):
    """Mouse-drag the three dock separators and report the resulting geometry."""
    folder = out/'resize'; folder.mkdir()
    w.workspaces.apply('SIMULATION'); w.tabs.setCurrentIndex(2); pump(app, 1.)
    r = {}
    for dock, name in ((w.tree_dock, 'left'), (w.inspector_dock, 'right'), (w.engineering_dock, 'bottom')):
        dock.show(); pump(app, .3)
    w.grab().save(str(folder/'00_before.png'))
    central = w.centralWidget().geometry()
    # LEFT separator: between the left dock and the central widget.
    g = w.tree_dock.geometry(); left_sep = QPoint(g.right()+2, g.center().y())
    before = g.width(); drag(app, w, left_sep, QPoint(left_sep.x()+140, left_sep.y()))
    r['left'] = dict(before=before, after_wider=w.tree_dock.geometry().width(), separator=[left_sep.x(), left_sep.y()],
                     cursor=str(w.cursor().shape()))
    w.grab().save(str(folder/'01_left_wider.png'))
    g = w.tree_dock.geometry(); drag(app, w, QPoint(g.right()+2, g.center().y()), QPoint(g.right()-200, g.center().y()))
    r['left']['after_narrower'] = w.tree_dock.geometry().width()
    # RIGHT separator.
    g = w.inspector_dock.geometry(); right_sep = QPoint(g.left()-3, g.center().y())
    before = g.width(); drag(app, w, right_sep, QPoint(right_sep.x()-160, right_sep.y()))
    r['right'] = dict(before=before, after_wider=w.inspector_dock.geometry().width(), separator=[right_sep.x(), right_sep.y()])
    w.grab().save(str(folder/'02_right_wider.png'))
    g = w.inspector_dock.geometry(); drag(app, w, QPoint(g.left()-3, g.center().y()), QPoint(g.left()+200, g.center().y()))
    r['right']['after_narrower'] = w.inspector_dock.geometry().width()
    # BOTTOM separator: between the central widget and the bottom dock.
    g = w.engineering_dock.geometry(); bottom_sep = QPoint(g.center().x(), g.top()-3)
    before = g.height(); drag(app, w, bottom_sep, QPoint(bottom_sep.x(), bottom_sep.y()-220))
    r['bottom'] = dict(before=before, after_up=w.engineering_dock.geometry().height(), separator=[bottom_sep.x(), bottom_sep.y()],
                       central_min_height=w.centralWidget().minimumSizeHint().height(), central_min=w.centralWidget().minimumHeight(),
                       window=[w.width(), w.height()])
    w.grab().save(str(folder/'03_bottom_up.png'))
    g = w.engineering_dock.geometry(); drag(app, w, QPoint(g.center().x(), g.top()-3), QPoint(g.center().x(), g.top()+260))
    r['bottom']['after_down'] = w.engineering_dock.geometry().height()
    w.grab().save(str(folder/'04_bottom_down.png'))
    # Hover cursor feedback on each separator (no button pressed).
    cursors = {}
    for name, pos in (('left', QPoint(w.tree_dock.geometry().right()+3, w.tree_dock.geometry().center().y())),
                      ('right', QPoint(w.inspector_dock.geometry().left()-3, w.inspector_dock.geometry().center().y())),
                      ('bottom', QPoint(w.engineering_dock.geometry().center().x(), w.engineering_dock.geometry().top()-3))):
        QTest.mouseMove(w, pos, 30); app.processEvents(); pump(app, .2); cursors[name] = str(w.cursor().shape())
    r['hover_cursors'] = cursors
    # Persistence across a restart + Reset Workspace Layout.
    w.workspaces.remember_layout(); kept = dict(left=w.tree_dock.geometry().width(), right=w.inspector_dock.geometry().width(), bottom=w.engineering_dock.geometry().height())
    r['persist'] = dict(before_restart=kept)
    report['_restart_sizes'] = kept
    r['page_minimums'] = {w.tabs.tabText(i): [w.tabs.widget(i).minimumSizeHint().width(), w.tabs.widget(i).minimumSizeHint().height()] for i in range(w.tabs.count())}
    r['central_min'] = [w.centralWidget().minimumWidth(), w.centralWidget().minimumHeight()]
    r['dock_limits'] = {name: dict(min=[d.minimumWidth(), d.minimumHeight()], max=[d.maximumWidth(), d.maximumHeight()],
                                   widget_min=[d.widget().minimumWidth(), d.widget().minimumHeight()], widget_max=[d.widget().maximumWidth(), d.widget().maximumHeight()])
                        for name, d in (('left', w.tree_dock), ('right', w.inspector_dock), ('bottom', w.engineering_dock), ('catalog', w.catalog_dock))}
    report['separators'] = r


def main(out, sections):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    app = QApplication.instance() or QApplication([])
    report = dict(sections=sections); path = out/'workflow_probe.json'
    w = pa.make_window(out); pump(app, 2.)
    try:
        for name, fn in (('workflow', lambda *a: workflow(*a, 'install' in sections)), ('families', family_matrix), ('separators', separators),
                         ('change', change_component_path)):
            if name not in sections:
                continue
            try:
                fn(app, w, out, report)
            except Exception:
                import traceback; report[name+'_error'] = traceback.format_exc()
            report.setdefault('ui_errors_after', {})[name] = w.motion.feedback.errors
            path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')
        if report.get('_restart_sizes'):
            pa.close(app, w); w = pa.make_window(out); pump(app, 2.5)
            after = dict(left=w.tree_dock.geometry().width(), right=w.inspector_dock.geometry().width(), bottom=w.engineering_dock.geometry().height())
            report['separators']['persist']['after_restart'] = after
            w.grab().save(str(out/'resize'/'05_after_restart.png'))
            w.workspaces.reset_layout(); pump(app, .8)
            report['separators']['persist']['after_reset'] = dict(left=w.tree_dock.geometry().width(), right=w.inspector_dock.geometry().width(), bottom=w.engineering_dock.geometry().height())
            w.grab().save(str(out/'resize'/'06_after_reset.png'))
            path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')
        if report.get('reopen_path2'):
            pa.close(app, w); w = pa.make_window(out); pump(app, 2.)
            from marine_sat_sim.application.project import load_project
            from marine_sat_sim.components.catalog import assembly_for
            w.install_project(load_project(Path(report['reopen_path2'])), Path(report['reopen_path2'])); pump(app, 1.5)
            report['reopened_assembly'] = {k: i.definition_id for k, i in assembly_for(w.project).instances.items()}
            report['reopen_matches'] = report['reopened_assembly'] == report['saved_assembly']
            for fam in ('imu', 'gearbox', 'current_sensor'):
                w.select_component(fam); w.camera.setCurrentText('Selected Component'); pump(app, 1.)
                w.viewport.grabFramebuffer().save(str(out/'change_component'/f'reopened_{fam}_3d.png'))
            path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')
        if report.get('reopen_path'):
            pa.close(app, w); w = pa.make_window(out); pump(app, 2.)
            from marine_sat_sim.application.project import load_project
            from marine_sat_sim.components.catalog import assembly_for
            w.install_project(load_project(Path(report['reopen_path'])), Path(report['reopen_path'])); pump(app, 1.5)
            report['reopened_gearbox'] = assembly_for(w.project).instances['gearbox'].definition_id
            w.select_component('gearbox'); w.camera.setCurrentText('Selected Component'); pump(app, 1.2)
            w.viewport.grabFramebuffer().save(str(out/'workflow'/'reopened_3d.png'))
    finally:
        pa.close(app, w)
        path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1], sys.argv[2:] or ['workflow', 'families', 'separators', 'change'])
