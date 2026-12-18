"""Central COMMAND REGISTRY, command search (Ctrl+K / Ctrl+Shift+P) and Quick Access. UI ONLY.

Every command is a real action of the existing application (execute, select a preset,
switch a tab, open a panel, toggle a display option or focus a control). Commands carry a
discoverable path ("Scenario > Sea State > Rough") so search also teaches the interface.
The Quick Access toolbar is user-customisable (add / remove / reorder) and persisted
through gui/workspace.settings().
"""
from __future__ import annotations
import math
import re
from dataclasses import dataclass, field
from typing import Callable

from PySide6.QtCore import QEvent, QObject, QPoint, Qt, QTimer, Signal
from PySide6.QtGui import QAction, QKeySequence, QShortcut
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QDialog, QDialogButtonBox, QFrame, QHBoxLayout, QLabel, QLineEdit,
                               QListWidget, QListWidgetItem, QMenu, QPlainTextEdit, QPushButton, QToolBar, QToolButton, QVBoxLayout,
                               QWidget)

KINDS = ('EXECUTE', 'SELECT', 'TAB', 'PANEL', 'TOGGLE', 'FOCUS')
# Synonyms expand a query word into extra words matched against title/path/aliases.
SYNONYMS = {
    'turn': ('maneuver', 'port', 'starboard', 'course', 'heading', 's-curve'),
    'heading': ('maneuver', 'course', 'turn'), 'course': ('maneuver', 'heading'),
    'sea': ('ocean', 'wave', 'sea state'), 'ocean': ('sea', 'wave'), 'wave': ('sea', 'ocean'),
    'camera': ('view',), 'view': ('camera',), 'dish': ('antenna', 'reflector'), 'antenna': ('dish', 'tracking'),
    'motor': ('servo', 'drive', 'actuator'), 'servo': ('motor',), 'imu': ('inertial', 'sensor'),
    'encoder': ('angle sensor', 'sensor'), 'showcase': ('demo', 'rough', 'course change', 'tracking'),
    'demo': ('showcase',), 'workspace': ('layout',), 'layout': ('workspace',), 'export': ('csv', 'mat', 'report'),
    'wind': ('anemometer', 'vane', 'air flow'), 'anemometer': ('wind',), 'replay': ('playback',),
    'component': ('library', 'catalog'), 'components': ('library', 'catalog', 'component'),
    'commands': ('command',), 'start': ('run',), 'play': ('run', 'resume'), 'gear': ('gearbox',),
    'drive': ('drive design', 'sizing', 'motor'), 'sizing': ('drive design',),
    'estimator': ('attitude', 'advanced', 'filter'), 'controller': ('pid', 'advanced', 'law'), 'advanced': ('estimator', 'controller', 'mode'),
    'verdict': ('result', 'manifest', 'requirement'), 'manifest': ('record', 'verdict', 'provenance'), 'result': ('verdict', 'manifest'),
}
# Query words that name a VIEW: for these the EXECUTE kind bonus is withheld so a project-mutating
# command (showcase: rough sea + course change) never outranks the camera command the word describes.
VIEW_WORDS = ('tracking', 'view', 'camera', 'bow', 'stern', 'follow', 'orbit', 'close-up', 'closeup', 'overview', 'los')


@dataclass
class Command:
    id: str
    title: str
    path: str
    kind: str
    callback: Callable
    aliases: tuple = ()
    enabled: Callable = field(default=lambda: True)
    quick_access: bool = True

    def text(self):
        return ' '.join((self.title, self.path, ' '.join(self.aliases))).lower()


def _words(text):
    return [w for w in re.split(r'[\s/>·,+_\-]+', text.lower()) if w]


def _subsequence(needle, hay):
    it = iter(hay)
    return all(ch in it for ch in needle)


def score(command, query):
    """Fuzzy score (higher is better, 0 = no match). Every query word must match
    the title/path/aliases as a word prefix, substring, synonym or ordered subsequence."""
    words = _words(query)
    if not words:
        return 1.
    title = command.title.lower(); text = command.text(); hay_words = _words(text)
    total = 0.
    for word in words:
        options = (word,) + SYNONYMS.get(word, ())
        best = 0.
        for k, option in enumerate(options):
            weight = 1. if k == 0 else .6
            if title.startswith(option):
                best = max(best, 10*weight)
            elif any(w.startswith(option) for w in _words(title)):
                best = max(best, 8*weight)
            elif any(w.startswith(option) for w in hay_words):
                best = max(best, 6*weight)
            elif len(option) >= 5 and option in text:
                best = max(best, 4*weight)
            elif len(option) >= 4 and any(len(option) <= len(w) <= len(option) + 2 and _subsequence(option, w) and w[0] == option[0]
                                          for w in _words(title)):
                best = max(best, 1.5*weight)   # typo tolerance inside one word ('trackng' -> 'tracking')
        if best == 0.:
            return 0.
        total += best
    execute_bonus = 2. if command.kind == 'EXECUTE' and not any(w in VIEW_WORDS for w in words) else 0.
    return total + execute_bonus - .01*len(command.title)


class CommandRegistry(QObject):
    changed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent); self.commands = {}

    def add(self, cid, title, path, kind, callback, aliases=(), enabled=None, quick_access=True):
        assert kind in KINDS, kind
        self.commands[cid] = Command(cid, title, path, kind, callback, tuple(aliases), enabled or (lambda: True), quick_access)
        return self.commands[cid]

    def search(self, query, limit=25):
        ranked = sorted(((score(c, query), c) for c in self.commands.values()), key=lambda sc: (-sc[0], sc[1].title))
        return [c for s, c in ranked if s > 0][:limit]

    def get(self, cid):
        return self.commands.get(cid)

    def run(self, cid):
        command = self.commands[cid]
        if not command.enabled():
            raise ValueError(f'{command.title} is not available now')
        return command.callback()


# ---------------------------------------------------------------- registry contents
def build_registry(main):
    """Commands bound to the existing MainWindow actions/widgets. No duplicated behaviour."""
    from marine_sat_sim.application.sea_presets import PRESETS
    from marine_sat_sim.application.maneuvers import TYPES
    reg = CommandRegistry(main); act = main.actions
    conditions = main.motion.conditions

    def trigger(name):
        return lambda: act[name].trigger()

    def enabled(name):
        return lambda: act[name].isEnabled()

    def idle():
        """Scenario / wind / maneuver / workspace commands mutate the project or the layout: available only
        when no run, replay, experiment, comparison or installation holds the project (busy_reason() == '')."""
        return main.busy_reason() == ''

    def editable():
        return idle() and getattr(main, 'replay', None) is None
    for name, aliases in [('Run', ('start', 'simulate', 'play')), ('Pause', ('hold',)), ('Resume', ('continue',)),
                          ('Stop', ('halt', 'abort')), ('Reset', ('clear',))]:
        reg.add('sim.'+name.lower(), name, 'Simulation > '+name, 'EXECUTE', trigger(name), aliases, enabled(name))
    for name, aliases in [('New', ('new project',)), ('Open', ('load project',)), ('Save', ('store project',))]:
        reg.add('file.'+name.lower(), name+' project', 'File > '+name, 'EXECUTE', trigger(name), aliases, enabled(name))
    reg.add('file.save_as', 'Save project as…', 'File > Save As', 'EXECUTE', lambda: act['Save As'].trigger())
    reg.add('file.replay', 'Replay saved run (CSV)…', 'File > Replay CSV', 'EXECUTE', lambda: act['Replay'].trigger(), ('playback', 'results'))
    reg.add('file.log', 'Open log', 'File > Open Log', 'EXECUTE', lambda: main.safe(main.open_log), ('events',))
    # Scenario: sea states, wind, maneuvers, showcase
    labels = {'HIGHEST': 'Highest Supported'}
    for key, preset in PRESETS.items():
        label = labels.get(key, key.title())
        reg.add('sea.'+key.lower(), f'{label} sea (Hs {preset.hs_m:g} m / Tp {preset.tp_s:g} s)', 'Scenario > Sea State > '+label,
                'SELECT', lambda k=key: conditions.select_sea(k), ('sea state', 'ocean', 'waves', key.lower()), editable)
    reg.add('sea.custom', 'Custom sea state (Hs / Tp)', 'Scenario > Sea State > Custom', 'FOCUS', lambda: conditions.focus(conditions.hs), ('sea state',), editable)
    reg.add('sea.state', 'Sea State selector', 'Scenario > Sea State', 'FOCUS', lambda: conditions.focus(conditions.sea), ('ocean', 'waves'), editable)
    reg.add('wind.speed', 'Wind speed (TRUE WIND, m/s; VESSEL FORWARD-SPEED CONTRIBUTION NOT MODELLED)', 'Scenario > Wind > Speed', 'FOCUS', lambda: conditions.focus(conditions.wind_speed), ('anemometer',), editable)
    reg.add('wind.direction', 'Wind direction (FROM, deg)', 'Scenario > Wind > Direction', 'FOCUS', lambda: conditions.focus(conditions.wind_from), ('vane',), editable)
    reg.add('wind.apply', 'Apply wind', 'Scenario > Wind > Apply', 'EXECUTE', lambda: main.safe(conditions.apply_wind), (), editable)
    for speed, label in ((0., 'Calm (0 m/s)'), (4., 'Light (4 m/s)'), (10., 'Fresh (10 m/s)'), (20., 'Highest supported (20 m/s)')):
        reg.add(f'wind.preset.{int(speed)}', f'Wind {label}', f'Scenario > Wind > {label}', 'SELECT',
                lambda s=speed: main.safe(lambda: conditions.apply_wind(speed=s)), ('wind speed', 'true wind'), editable)
    names = {'STRAIGHT': 'Straight course', 'PORT': 'Port turn', 'STARBOARD': 'Starboard turn', 'COURSE CHANGE': 'Course change',
             'S-CURVE': 'S-Curve', 'CUSTOM': 'Custom heading profile'}
    for kind in TYPES:
        reg.add('maneuver.'+kind.lower().replace(' ', '_'), names[kind] + ' (prescribed heading)', 'Vessel > Maneuver > '+names[kind],
                'SELECT', lambda k=kind: conditions.select_maneuver(k), ('maneuver', 'heading', 'turn' if kind != 'STRAIGHT' else 'straight'), editable)
    reg.add('maneuver.parameters', 'Maneuver parameters…', 'Vessel > Maneuver > Parameters', 'PANEL', lambda: main.safe(conditions.edit_maneuver), ('turn rate', 'heading'), editable)
    reg.add('showcase', 'Showcase: Rough sea + Course change + Antenna tracking (changes the scenario)', 'Scenario > Showcase', 'EXECUTE',
            lambda: main.safe(conditions.showcase), ('demo', 'rough', 'course', 'change', 'tracking', 'antenna'), editable)
    # View: cameras, fit, display toggles, quality
    camera_names = {'FOLLOW': 'Vessel view (follow)', 'BOW': 'Bow view', 'STERN': 'Stern view', 'ANTENNA': 'Dish close-up',
                    'ENGINEERING': 'Engineering overview', 'FREE': 'Free orbit', 'Selected Component': 'Selected component view',
                    'TRACKING': 'Target / LOS view', 'ANTENNA TRACKING': 'Antenna tracking view', 'WIND INSTRUMENT': 'Wind instrument close-up', 'SEA LEVEL': 'Sea-level view (wave readability)'}
    for i in range(main.camera.count()):
        name = main.camera.itemText(i)
        reg.add('camera.'+name.lower().replace(' ', '_'), camera_names.get(name, name.title()), 'View > Camera > '+camera_names.get(name, name),
                'SELECT', lambda n=name: (main.tabs.setCurrentIndex(2), main.camera.setCurrentText(n)), ('camera', 'view', name.lower()))
    reg.add('view.fit_vessel', 'Fit vessel', 'View > Fit Vessel', 'EXECUTE', lambda: (main.tabs.setCurrentIndex(2), main.viewport_fit()), ('frame', 'zoom'))
    reg.add('view.fit_antenna', 'Fit antenna', 'View > Fit Antenna', 'EXECUTE', lambda: (main.tabs.setCurrentIndex(2), main.camera.setCurrentText('ANTENNA')), ('dish', 'zoom'))
    reg.add('view.fullscreen', 'Full screen 3D view', 'View > Full Screen', 'EXECUTE', lambda: main.safe(main.fullscreen_scene))
    reg.add('view.capture', 'Capture 3D view (PNG)', 'View > Capture', 'EXECUTE', lambda: main.safe(main.capture_scene), ('screenshot', 'image'))
    reg.add('view.overlays', 'Engineering overlays (LOS / boresight)', 'View > Overlays', 'TOGGLE', lambda: main.overlays.toggle(), ('los', 'boresight'))
    for key, action in main.display_actions.items():
        reg.add('display.'+key, action.text(), 'View > Display > '+action.text().split(' (')[0], 'TOGGLE', action.toggle, ('display', key.replace('_', ' ')))
    for quality in ('LOW', 'STANDARD', 'HIGH'):
        reg.add('quality.'+quality.lower(), f'Render quality {quality}', 'View > Quality > '+quality, 'SELECT', lambda q=quality: main.quality.setCurrentText(q), ('graphics',))
    for mode in ('MINIMAL', 'ENGINEERING', 'FULL', 'PAPER'):
        reg.add('hud.'+mode.lower(), f'HUD {mode.title()}', 'View > HUD > '+mode.title(), 'SELECT', lambda m=mode: main.hud_mode.setCurrentText(m))
    # Tabs / panels (one command per tab; the former analysis.plots / analysis.telemetry / analysis.experiments
    # duplicates of the same actions are folded into these entries through aliases).
    tab_aliases = {'Plots': ('analysis', 'charts', 'graphs', 'plots'), 'Analysis': ('plots', 'charts', 'graphs'),
                   'Telemetry': ('data', 'samples', 'table', 'raw data'), 'Data': ('telemetry', 'samples', 'table'),
                   'Experiments': ('batch', 'sweep', 'experiment manager')}
    for index in range(main.tabs.count()):
        label = main.tabs.tabText(index)
        reg.add('tab.'+re.sub(r'\W+', '_', label.lower()), f'{label} tab', 'Window > Tabs > '+label, 'TAB', lambda i=index: main.tabs.setCurrentIndex(i),
                tab_aliases.get(label, ()))
    install = getattr(main, 'installation', None)
    if install is not None:
        for mode, alias in (('NORMAL', 'installed'), ('SERVICE', 'maintenance'), ('EXPLODED', 'explode')):
            reg.add('service.'+mode.lower(), f'{mode.title()} view (component service)', 'Components > Service > '+mode.title(), 'SELECT',
                    lambda m=mode: (main.tabs.setCurrentIndex(2), install.mode.setCurrentText(m)), (alias, 'service view', 'exploded view'),
                    lambda: not install.active)
    reg.add('components.library', 'Component Library / Catalog', 'Components > Library', 'TAB',
            lambda: main.tabs.setCurrentWidget(main.components_workspace), ('catalog', 'parts', 'motor', 'encoder', 'imu', 'gearbox', 'dish'))
    reg.add('components.search', 'Search components…', 'Components > Library > Search', 'FOCUS',
            lambda: (main.tabs.setCurrentWidget(main.components_workspace), main.components_workspace.search.setFocus()), ('find part',))
    def show_panel(dock):
        show = getattr(main, 'show_bottom_panel', None)
        if callable(show):
            show(dock)
        else:
            dock.show(); dock.raise_()
    reg.add('components.change', 'Change component (choose candidate)', 'Components > Change Component', 'PANEL',
            lambda: show_panel(main.catalog_dock), ('replace', 'swap'))
    reg.add('components.install', 'Open Install / Change panel', 'Components > Install / Change panel', 'PANEL',
            lambda: show_panel(main.catalog_dock), ('install', 'replace', 'catalog panel'))
    if getattr(main, 'drive_dock', None) is not None:
        reg.add('drive.design', 'Drive design panel (antenna drive sizing)', 'Components > Drive Design', 'PANEL',
                lambda: show_panel(main.drive_dock), ('drive design', 'sizing', 'motor sizing', 'gearbox', 'torque', 'wind load'))
    reg.add('components.bench', 'Modular virtual test bench', 'Components > Test Bench', 'PANEL', lambda: main.show_component_layout(), ('bench',))
    reg.add('components.focus', 'Focus selected component', 'Components > Focus Selected', 'EXECUTE', lambda: main.components_workspace.locate())
    reg.add('analysis.compare', 'Compare two stored runs…', 'Analysis > Compare', 'EXECUTE', lambda: main.safe(main.compare_stored_runs), ('diff',))
    reg.add('export.csv', 'Export CSV + metadata…', 'Analysis > Export > CSV', 'EXECUTE', lambda: main.export('csv'), ('data',))
    reg.add('export.mat', 'Export MATLAB MAT…', 'Analysis > Export > MAT', 'EXECUTE', lambda: main.export('mat'), ('matlab',))
    reg.add('export.report', 'Engineering report from stored run…', 'Analysis > Export > Report', 'EXECUTE', lambda: main.safe(main.export_engineering_report))
    reg.add('audio.settings', 'Audio settings…', 'Settings > Audio', 'PANEL', lambda: main.safe(main._audio_settings), ('sound', 'volume'))
    ws = lambda: main.workspaces                                  # resolved at execution time
    for name in ('SIMULATION', 'COMPONENT LAB', 'ANALYSIS'):
        reg.add('workspace.'+name.lower().replace(' ', '_'), f'Workspace: {name.title()}', 'Window > Workspace > '+name.title(), 'SELECT',
                lambda n=name: ws().apply(n), ('workspace', 'layout', 'perspective'), idle)
    reg.add('workspace.save', 'Save current workspace', 'Window > Workspace > Save', 'EXECUTE', lambda: main.safe(lambda: ws().save_current()),
            ('workspace', 'layout'), idle)
    reg.add('workspace.new', 'New custom workspace…', 'Window > Workspace > New', 'PANEL', lambda: main.safe(lambda: ws().create()),
            ('workspace', 'layout', 'custom', 'create'), idle)
    reg.add('workspace.rename', 'Rename workspace…', 'Window > Workspace > Rename', 'PANEL', lambda: main.safe(lambda: ws().rename()),
            ('workspace', 'layout'), idle)
    reg.add('workspace.delete', 'Delete workspace… (custom workspaces only)', 'Window > Workspace > Delete', 'PANEL',
            lambda: main.safe(lambda: ws().delete_current()), ('workspace', 'layout', 'remove'), idle)
    reg.add('workspace.reset', 'Reset ALL workspaces (built-in SIMULATION, toolbars, layouts)', 'Window > Workspace > Reset all', 'EXECUTE',
            lambda: main.safe(lambda: ws().reset()), ('workspace', 'layout', 'restore'), idle)
    for level in ('OFF', 'LOW', 'NORMAL', 'HIGH'):
        reg.add('ocean_life.'+level.lower(), f'Ocean life {level} (presentation-only fish)', 'Scenario > Environment > Ocean Life > '+level, 'SELECT',
                lambda l=level: main.safe(lambda: main.change_display('ocean_life', l)), ('fish', 'ocean life', 'environment', 'sea life'))
    reg.add('workspace.reset_layout', 'Reset layout of this workspace (panel sizes only)', 'Window > Workspace > Reset layout', 'EXECUTE',
            lambda: main.safe(lambda: ws().reset_layout()), ('workspace', 'layout', 'panel', 'resize', 'dock', 'restore'), idle)
    reg.add('toolbars.customize', 'Customize toolbars (show / hide / order)…', 'Window > Toolbars > Customize', 'PANEL',
            lambda: main.safe(lambda: ws().customize_toolbars()), ('toolbar', 'workspace', 'layout'))
    reg.add('quick_access.customize', 'Customize Quick Access…', 'Window > Quick Access > Customize', 'PANEL',
            lambda: main.safe(lambda: main.quick_access.customize()), ('quick access', 'favorites', 'pin', 'toolbar'))
    reg.add('commands.search', 'Search commands (command palette)', 'Help > Search Commands  Ctrl+K', 'FOCUS',
            lambda: (main.command_search.setFocus(), main.command_search.selectAll()), ('commands', 'palette', 'find', 'help'))
    reg.add('help.commands', 'Help: what the command search does and which commands exist', 'Help > Commands', 'PANEL',
            lambda: show_help(main, reg), ('help', 'commands', 'shortcuts', 'ctrl+k', 'how'))
    add_engineering_commands(reg, main, show_panel, idle)
    return reg


def add_engineering_commands(reg, main, show_panel, idle):
    """ADVANCED, estimator / controller, run manifest and verdict, experiments and DRIVE DESIGN. Every command here opens, selects or focuses a panel or an editor:
    none of them changes the configuration or starts a run; a command that would change it only brings its editor into view."""
    from . import run_gate

    def open_dock(dock):
        responsive = getattr(main, 'responsive', None)
        if responsive is not None:
            responsive.expand()
        dock.show(); dock.raise_()

    def advanced_widget(kind, name):
        panel = getattr(main, 'advanced_panel', None)
        widget = panel.findChild(kind, name) if panel is not None else None
        if widget is None:
            raise ValueError(f'{name} is not available in the ADVANCED panel')
        open_dock(main.advanced_dock)
        scroll = main.advanced_dock.widget()
        if hasattr(scroll, 'ensureWidgetVisible'):
            scroll.ensureWidgetVisible(widget)
        widget.setFocus()

    def drive_widget(name):
        show_panel(main.drive_dock)
        widget = getattr(main.drive_design, name)
        widget.setFocus()

    def comparison_active():
        dialog = getattr(main, '_parametric_dialog', None)
        return bool(dialog and dialog.worker and dialog.worker.isRunning())
    if getattr(main, 'advanced_dock', None) is not None:
        reg.add('advanced.panel', 'ADVANCED ENGINEERING MODE panel', 'Components > ADVANCED ENGINEERING MODE', 'PANEL', lambda: open_dock(main.advanced_dock),
                ('advanced', 'engineering mode', 'historical', 'numerics', 'integrator'))
        reg.add('advanced.mode', 'Model mode selector (HISTORICAL / ADVANCED)', 'Components > ADVANCED ENGINEERING MODE > Mode', 'FOCUS',
                lambda: advanced_widget(QComboBox, 'advancedModeToggle'), ('mode', 'historical', 'advanced'))
        reg.add('advanced.estimator', 'Attitude estimator selection (ADVANCED; opens the selector)', 'Components > ADVANCED ENGINEERING MODE > Estimator', 'FOCUS',
                lambda: main.advanced_panel.review_estimator(), ('estimator', 'attitude', 'filter', 'complementary', 'sensor aided'))
        reg.add('advanced.controller', 'Controller law per axis (ADVANCED; opens the selector)', 'Components > ADVANCED ENGINEERING MODE > Controller', 'FOCUS',
                lambda: advanced_widget(QComboBox, 'azController'), ('controller', 'pid', 'travel aware', 'gains', 'law'))
    reg.add('run.manifest', 'Run manifest and result verdict (active configuration, last run record)', 'Analysis > Run manifest / verdict', 'PANEL',
            lambda: run_gate.show_manifest(main), ('manifest', 'verdict', 'result', 'requirement', 'record', 'provenance', 'hash', 'identity'))
    reg.add('experiments.new', 'New experiment from the current project… (opens the editor)', 'Analysis > Experiments > New', 'PANEL',
            lambda: (main.tabs.setCurrentWidget(main.experiments), main.safe(main.experiments.new)), ('experiment', 'batch', 'sweep', 'seeds'), idle)
    reg.add('experiments.component', 'Component experiment: installed vs candidate', 'Components > Component experiment', 'TAB',
            lambda: (main.tabs.setCurrentWidget(main.components_workspace), main.components_workspace.tabs.setCurrentIndex(3)),
            ('experiment', 'compare component', 'installed candidate'))
    if getattr(main, 'drive_dock', None) is not None:
        reg.add('drive.apply', 'DRIVE DESIGN: Apply design (focuses the button, applies nothing)', 'Components > Drive Design > Apply', 'FOCUS',
                lambda: drive_widget('apply_button'), ('drive design', 'apply', 'candidate'))
        reg.add('drive.compare', 'DRIVE DESIGN: Compare baseline vs candidate (focuses the button, runs nothing)', 'Components > Drive Design > Compare', 'FOCUS',
                lambda: drive_widget('compare_button'), ('drive design', 'compare', 'baseline', 'candidate'))
        reg.add('drive.revert', 'DRIVE DESIGN: Revert to baseline (focuses the button, reverts nothing)', 'Components > Drive Design > Revert', 'FOCUS',
                lambda: drive_widget('revert'), ('drive design', 'revert', 'baseline'))
        reg.add('drive.cancel', 'DRIVE DESIGN: Cancel the running comparison', 'Components > Drive Design > Cancel comparison', 'EXECUTE',
                lambda: main.safe(main.cancel_drive_comparison), ('drive design', 'cancel', 'stop', 'abort', 'comparison'), lambda: main.drive_design_busy())
    reg.add('library.cancel', 'Component Library: Cancel the running configuration run', 'Components > Library > Cancel run', 'EXECUTE',
            lambda: main.safe(main._parametric_dialog.cancel_run), ('library', 'cancel', 'stop', 'abort', 'configuration run'), comparison_active)


GROUP_NOTES = dict(Simulation='run controls', File='project files, replay, log', Scenario='sea, wind, maneuver', Vessel='maneuvers', View='cameras, display, quality',
                   Window='tabs, workspaces, toolbars', Components='library, install, DRIVE DESIGN, ADVANCED', Analysis='compare, export, manifest, experiments',
                   Settings='audio', Help='command search')


def help_text(reg):
    """What the command search does and the commands it holds, by group."""
    groups = {}
    for command in reg.commands.values():
        groups.setdefault(command.path.split(' > ')[0].split('  ')[0], []).append(command)
    lines = ['COMMAND SEARCH (Ctrl+K or Ctrl+Shift+P)', '',
             'Type a word or two; Enter runs the highlighted command, Esc closes. A command that is greyed out says why it is not available now (a run, replay or experiment holds the project).', '',
             'KINDS', '  EXECUTE runs an action · SELECT chooses an option · TAB / PANEL opens a page, panel or editor · TOGGLE switches a display option · FOCUS moves the cursor to a control',
             '  A command that would change the configuration (apply a design, pick an estimator or controller, create an experiment) only opens its editor: you confirm there.', '', 'COMMANDS BY GROUP']
    for group in sorted(groups):
        titles = sorted(c.title for c in groups[group])
        lines.append(f"  {group} ({len(titles)})" + (f' · {GROUP_NOTES[group]}' if group in GROUP_NOTES else ''))
        lines.extend('      ' + title for title in titles)
    return '\n'.join(lines)


def show_help(main, reg):
    dialog = getattr(main, 'command_help_dialog', None)
    if dialog is None:
        dialog = main.command_help_dialog = QDialog(main); dialog.setObjectName('commandHelpDialog'); dialog.setWindowTitle('Command search · help')
        dialog.resize(720, 560); layout = QVBoxLayout(dialog)
        dialog.text = QPlainTextEdit(); dialog.text.setReadOnly(True); dialog.text.setObjectName('commandHelpText'); layout.addWidget(dialog.text)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close); buttons.rejected.connect(dialog.close); layout.addWidget(buttons)
    dialog.text.setPlainText(help_text(reg))
    dialog.show(); dialog.raise_()
    return dialog


def add_component_entries(reg, main):
    """Searchable components: the installed catalog definitions and the evidence library
    (manufacturer records). Each opens the Component Library filtered to that entry."""
    entries = []

    def open_library(text='', category=None):
        from .parametric import open_parametric
        open_parametric(main); dialog = main._parametric_dialog; lib = dialog.library
        dialog.tabs.setCurrentWidget(lib)
        if category:
            items = lib.categories.findItems(category, Qt.MatchFlag.MatchExactly)
            if items:
                lib.categories.setCurrentItem(items[0])
        lib.search.setText(text)
    reg.add('components.evidence', 'Component evidence library (manufacturer datasheets)', 'Components > Library > Evidence library',
            'PANEL', lambda: main.safe(open_library), ('datasheet', 'manufacturer', 'provenance', 'real components', 'library'))
    try:
        for d in main.components_workspace.catalog.definitions.values():
            entries.append((d.id, d.name, str(getattr(d.category, 'value', d.category)), d.manufacturer or '', d.model_number or '', False))
    except Exception:
        pass
    try:
        from marine_sat_sim.components.library import load_library
        from marine_sat_sim.components.catalog import generic_catalog
        records = load_library(generic_catalog())
        try:
            from marine_sat_sim.application.component_extension import load_extension
            records.update(load_extension(records))
        except Exception:
            pass
        for r in records.values():
            if r.collection != 'GENERIC ENGINEERING COMPONENTS':
                entries.append((r.component_id, r.display_name, r.component_type, r.manufacturer or '', r.model, True))
    except Exception:
        pass
    seen = set()
    for cid, name, category, maker, model, evidence in entries:
        if cid in seen:
            continue
        seen.add(cid)

        def open_entry(text=(model or name), library=evidence, category=category):
            if library:
                main.safe(lambda: open_library(text, category)); return
            main.tabs.setCurrentWidget(main.components_workspace)
            main.components_workspace.search.setText(text)
        reg.add('component.'+cid, name, f'Components > Library > {category.title() or "Component"}', 'PANEL', open_entry,
                (category.lower(), maker.lower(), model.lower(), 'component', 'library'), quick_access=False)


# ---------------------------------------------------------------- search UI
class CommandPalette(QFrame):
    """Popup result list under the search field; Enter runs, the star adds to Quick Access."""

    def __init__(self, field, registry, quick, main):
        super().__init__(main, Qt.WindowType.Popup | Qt.WindowType.FramelessWindowHint)
        self.field, self.registry, self.quick, self.main = field, registry, quick, main
        self.setObjectName('commandPalette'); self.setMinimumWidth(520)
        layout = QVBoxLayout(self); layout.setContentsMargins(6, 6, 6, 6)
        self.list = QListWidget(); self.list.setObjectName('commandResults'); self.list.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.list.itemActivated.connect(lambda item: self.execute(item.data(Qt.ItemDataRole.UserRole)))
        self.list.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self.list.customContextMenuRequested.connect(self.context_menu)
        layout.addWidget(self.list)
        self.hint = QLabel('Enter: run · ☆: add to Quick Access · Esc: close'); self.hint.setObjectName('metricCaption'); layout.addWidget(self.hint)
        self.setStyleSheet('QFrame#commandPalette{background:#132536;border:1px solid #3b6a85;border-radius:6px;}'
                           'QListWidget::item:selected{background:#1f4a63;}')
        self.results = []

    def populate(self, query):
        self.list.clear(); self.results = self.registry.search(query)
        for command in self.results:
            item = QListWidgetItem(); item.setData(Qt.ItemDataRole.UserRole, command.id); self.list.addItem(item)
            row = QWidget(); h = QHBoxLayout(row); h.setContentsMargins(6, 3, 6, 3)
            available = command.enabled()
            label = QLabel(f'<b>{command.title}</b><br><span style="color:#8fb0c2">{command.path}</span>'
                           + ('' if available else ' <span style="color:#c98f6b">· not available now</span>'))
            h.addWidget(label, 1)
            kind = QLabel(command.kind); kind.setObjectName('metricCaption'); h.addWidget(kind)
            star = QToolButton(); star.setText('★' if command.id in self.quick.ids else '☆'); star.setObjectName('quickAccessStar')
            star.setToolTip('Remove from Quick Access' if command.id in self.quick.ids else 'Add to Quick Access')
            star.setEnabled(command.quick_access)
            star.clicked.connect(lambda _=False, cid=command.id, b=star: self.toggle_quick(cid, b))
            h.addWidget(star)
            item.setSizeHint(row.sizeHint()); self.list.setItemWidget(item, row)
        if self.results:
            self.list.setCurrentRow(0)
        self.list.setFixedHeight(min(420, 12 + sum(self.list.sizeHintForRow(i) for i in range(self.list.count()))) if self.results else 40)
        self.adjustSize()

    def toggle_quick(self, cid, button):
        if cid in self.quick.ids:
            self.quick.remove(cid); button.setText('☆')
        else:
            self.quick.add(cid); button.setText('★')

    def context_menu(self, point):
        item = self.list.itemAt(point)
        if item is None:
            return
        cid = item.data(Qt.ItemDataRole.UserRole); menu = QMenu(self)
        menu.addAction('Run', lambda: self.execute(cid))
        if cid in self.quick.ids:
            menu.addAction('Remove from Quick Access', lambda: self.quick.remove(cid))
        else:
            menu.addAction('Add to Quick Access', lambda: self.quick.add(cid))
        menu.exec(self.list.mapToGlobal(point))

    def show_under(self):
        pos = self.field.mapToGlobal(QPoint(self.field.width() - max(self.width(), 520), self.field.height() + 2))
        self.move(pos); self.show(); self.field.setFocus()

    def execute(self, cid):
        command = self.registry.get(cid)
        if command is None:
            return
        self.hide(); self.field.clear()
        feedback = getattr(getattr(self.main, 'motion', None), 'feedback', None)
        try:
            if not command.enabled():
                raise ValueError(f'{command.title} is not available now')
            self.registry.run(cid)
            if feedback:
                feedback.show(f'{command.path.upper()} ✓', '#65d69a', 2600)
        except Exception as exc:
            if feedback:
                feedback.show(f'{command.title.upper()} · {exc}', '#ff8f80', 4000)
            self.main.message('WARNING', f'{command.title}: {exc}')

    def keyPressEvent(self, event):
        if event.key() == Qt.Key.Key_Escape:
            self.hide(); return
        if event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter) and self.list.currentItem():
            self.execute(self.list.currentItem().data(Qt.ItemDataRole.UserRole)); return
        if event.key() in (Qt.Key.Key_Up, Qt.Key.Key_Down):
            self.list.keyPressEvent(event); return
        self.field.setFocus(); self.field.event(event)


class SearchField(QLineEdit):
    """Top-level 'Search commands…' field in the menu bar corner."""

    def __init__(self, main):
        super().__init__(); self.main = main; self.palette = None
        self.setObjectName('commandSearch'); self.setPlaceholderText('Search commands…   Ctrl+K')
        self.setClearButtonEnabled(True); self.setMinimumWidth(300)
        self.setToolTip('Search every command: simulation, sea state, wind, maneuvers, cameras, components, analysis, workspaces.\n'
                        'Ctrl+K or Ctrl+Shift+P · Enter runs the highlighted command · ☆ adds it to Quick Access.')
        self.textEdited.connect(self.update_results)

    def focusInEvent(self, event):
        super().focusInEvent(event)
        if self.palette is not None and not self.palette.isVisible():
            QTimer.singleShot(0, lambda: self.update_results(self.text()))

    def update_results(self, text):
        self.palette.populate(text); self.palette.show_under()

    def keyPressEvent(self, event):
        if self.palette is not None and self.palette.isVisible():
            if event.key() in (Qt.Key.Key_Up, Qt.Key.Key_Down):
                self.palette.list.keyPressEvent(event); return
            if event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter) and self.palette.list.currentItem():
                self.palette.execute(self.palette.list.currentItem().data(Qt.ItemDataRole.UserRole)); return
            if event.key() == Qt.Key.Key_Escape:
                self.palette.hide(); self.clear(); return
        super().keyPressEvent(event)


class QuickAccess(QObject):
    """User-customisable Quick Access toolbar (add / remove / reorder), persisted."""
    DEFAULT = ('sim.run', 'sim.pause', 'sim.stop', 'showcase', 'camera.antenna_tracking', 'sea.rough')

    def __init__(self, main, registry, store):
        super().__init__(main); self.main, self.registry, self.store = main, registry, store
        self.toolbar = QToolBar('Quick Access'); self.toolbar.setObjectName('quickAccessToolbar'); self.toolbar.setMovable(False)
        self.ids = [cid for cid in store.quick_access(self.DEFAULT) if cid in registry.commands]
        self.rebuild()

    def rebuild(self):
        self.toolbar.clear(); self.toolbar.addWidget(QLabel(' Quick Access '))
        for cid in self.ids:
            command = self.registry.get(cid)
            action = QAction(command.title.split(' (')[0].split(':')[0], self.toolbar); action.setToolTip(command.title + '\n' + command.path)
            action.setObjectName('qa_'+cid)
            action.triggered.connect(lambda _=False, c=cid: self.run(c))
            self.toolbar.addAction(action)
        edit = QAction('Customize…', self.toolbar); edit.triggered.connect(self.customize); self.toolbar.addAction(edit)
        motion = getattr(self.main, 'motion', None)
        if motion is not None:
            QTimer.singleShot(0, motion.feedback.scan)

    def sync_enabled(self, reason=''):
        """Each button follows its command's availability: a Sea or Heading choice during a run is a disabled button that says why, not a refused click."""
        for action in self.toolbar.actions():
            name = action.objectName()
            command = self.registry.get(name[3:]) if name.startswith('qa_') else None
            if command is None:
                continue
            try:
                ok = bool(command.enabled())
            except Exception:
                ok = True
            tip = command.title + chr(10) + command.path
            if action.isEnabled() != ok:
                action.setEnabled(ok); action.setToolTip(tip if ok else f'Disabled: {reason or "not available now"}' + chr(10) + tip)

    def run(self, cid):
        command = self.registry.get(cid); feedback = getattr(getattr(self.main, 'motion', None), 'feedback', None)
        try:
            self.registry.run(cid)
            if feedback:
                feedback.show(f'{command.path.upper()} ✓', '#65d69a', 2400)
        except Exception as exc:
            if feedback:
                feedback.show(f'{command.title.upper()} · {exc}', '#ff8f80', 4000)
            self.main.message('WARNING', f'{command.title}: {exc}')

    def save(self):
        self.store.set_quick_access(self.ids); self.rebuild()

    def add(self, cid):
        if cid not in self.ids and cid in self.registry.commands:
            self.ids.append(cid); self.save()

    def remove(self, cid):
        if cid in self.ids:
            self.ids.remove(cid); self.save()

    def move(self, cid, delta):
        if cid in self.ids:
            i = self.ids.index(cid); j = max(0, min(len(self.ids) - 1, i + delta))
            self.ids.insert(j, self.ids.pop(i)); self.save()

    def reset(self):
        self.ids = [cid for cid in self.DEFAULT if cid in self.registry.commands]; self.save()

    def customize(self):
        dialog = QuickAccessDialog(self); dialog.exec()


class QuickAccessDialog(QDialog):
    def __init__(self, quick):
        super().__init__(quick.main); self.quick = quick; self.setWindowTitle('Customize Quick Access')
        layout = QVBoxLayout(self)
        self.filter = QLineEdit(); self.filter.setPlaceholderText('Search commands to add…'); layout.addWidget(self.filter)
        body = QHBoxLayout(); layout.addLayout(body)
        self.available = QListWidget(); self.available.setObjectName('qaAvailable'); body.addWidget(self.available, 1)
        buttons = QVBoxLayout(); body.addLayout(buttons)
        self.current = QListWidget(); self.current.setObjectName('qaCurrent'); body.addWidget(self.current, 1)
        for text, fn in (('Add →', self.add), ('← Remove', self.remove), ('Move up', lambda: self.move(-1)),
                         ('Move down', lambda: self.move(1)), ('Reset defaults', self.reset)):
            b = QPushButton(text); b.setObjectName('qa_'+re.sub(r'\W+', '_', text.lower()).strip('_')); b.clicked.connect(fn); buttons.addWidget(b)
        buttons.addStretch(1)
        box = QDialogButtonBox(QDialogButtonBox.StandardButton.Close); box.rejected.connect(self.reject); box.accepted.connect(self.accept)
        layout.addWidget(box)
        self.filter.textChanged.connect(self.refresh); self.refresh()
        self.resize(760, 440)

    def refresh(self, *_):
        self.available.clear()
        for c in self.quick.registry.search(self.filter.text(), 200):
            if c.quick_access and c.id not in self.quick.ids:
                item = QListWidgetItem(f'{c.title}    ·  {c.path}'); item.setData(Qt.ItemDataRole.UserRole, c.id); self.available.addItem(item)
        self.current.clear()
        for cid in self.quick.ids:
            c = self.quick.registry.get(cid)
            item = QListWidgetItem(f'{c.title}    ·  {c.path}'); item.setData(Qt.ItemDataRole.UserRole, cid); self.current.addItem(item)

    def _selected(self, widget):
        item = widget.currentItem(); return item.data(Qt.ItemDataRole.UserRole) if item else None

    def add(self):
        cid = self._selected(self.available)
        if cid:
            self.quick.add(cid); self.refresh()

    def remove(self):
        cid = self._selected(self.current)
        if cid:
            self.quick.remove(cid); self.refresh()

    def move(self, delta):
        cid = self._selected(self.current)
        if cid:
            self.quick.move(cid, delta); self.refresh()
            for i in range(self.current.count()):
                if self.current.item(i).data(Qt.ItemDataRole.UserRole) == cid:
                    self.current.setCurrentRow(i)

    def reset(self):
        self.quick.reset(); self.refresh()


def scenario_menu(main, registry):
    """Scenario menu: showcase first, then sea state, wind and maneuver commands (same registry)."""
    menu = main.menuBar().addMenu('Scenario'); main.scenario_menu = menu
    groups = (('showcase',), ('sea.',), ('wind.preset.', 'wind.apply'), ('maneuver.',))
    for group in groups:
        for command in registry.commands.values():
            if any(command.id == g or (g.endswith('.') and command.id.startswith(g)) for g in group):
                action = menu.addAction(command.title); action.setObjectName('menu_'+command.id)
                action.triggered.connect(lambda _=False, c=command.id: main.quick_access.run(c))
        menu.addSeparator()
    return menu


def configure(main, store):
    registry = build_registry(main); add_component_entries(registry, main)
    main.commands = registry
    quick = QuickAccess(main, registry, store); main.quick_access = quick
    field = SearchField(main); palette = CommandPalette(field, registry, quick, main); field.palette = palette
    holder = QWidget(); h = QHBoxLayout(holder); h.setContentsMargins(4, 2, 8, 2); h.addWidget(field)
    holder.setParent(main.menuBar())
    main.menuBar().setCornerWidget(holder, Qt.Corner.TopRightCorner)
    main.command_search = field; main._command_search_holder = holder; main._command_palette = palette
    scenario_menu(main, registry)
    for sequence in ('Ctrl+K', 'Ctrl+Shift+P'):
        shortcut = QShortcut(QKeySequence(sequence), main); shortcut.setContext(Qt.ShortcutContext.ApplicationShortcut)
        shortcut.activated.connect(lambda: (field.setFocus(), field.selectAll(), field.update_results(field.text())))
    return registry
