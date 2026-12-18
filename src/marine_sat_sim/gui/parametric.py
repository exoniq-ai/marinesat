"""Small opt-in workflow, sharing the existing component catalog and solver."""
from pathlib import Path
import ctypes
import json
import threading
from PySide6.QtCore import QThread,Signal
from PySide6.QtWidgets import (QDialog,QVBoxLayout,QHBoxLayout,QComboBox,QPushButton,
    QPlainTextEdit,QFileDialog,QMessageBox,QTabWidget,QTreeWidget,QTreeWidgetItem,QLabel,QWidget)
from marine_sat_sim.components.catalog import generic_catalog,assembly_for
from marine_sat_sim.parametric.assembly import from_project,hot_swap,compatibility,component_checks,ROLE_CATEGORY
from marine_sat_sim.parametric.models import canonical
from marine_sat_sim.parametric.runs import save_configuration,load_configuration,run_configuration,compare_runs,verify_run
from marine_sat_sim.parametric.presentation import visual_bindings
from . import run_gate
from . import engineering_view as ev


class RunCancelled(Exception):
    """Raised inside the run thread when the operator cancels; the run folder it leaves is never a result."""


class RunWorker(QThread):
    """The one engineering run entry in a thread. cancel() sets the token and stops the run thread with RunCancelled (the engine loop has no hook of its own); a
    cancelled run, or one that finished after the cancel, reports cancelled=True and no result."""
    result=Signal(object)
    def __init__(self,config,folder,parent):
        super().__init__(parent);self.config=config.model_copy(deep=True);self.folder=folder
        self.cancel_token=threading.Event();self._lock=threading.Lock();self._ident=None;self._executing=False
    def cancel(self):
        self.cancel_token.set()
        with self._lock:
            if self._executing and self._ident is not None:
                ctypes.pythonapi.PyThreadState_SetAsyncExc(ctypes.c_ulong(self._ident),ctypes.py_object(RunCancelled))
    def run(self):
        outcome=None
        try:
            from marine_sat_sim.engineering.runner import execute_parametric_run
            with self._lock:
                self._ident=threading.get_ident();self._executing=not self.cancel_token.is_set()
            if self._executing:execute_parametric_run(self.config,self.folder)
        except RunCancelled:pass
        except Exception:
            import traceback
            outcome=dict(error=traceback.format_exc())
        finally:
            with self._lock:
                self._executing=False
                if self._ident is not None:ctypes.pythonapi.PyThreadState_SetAsyncExc(ctypes.c_ulong(self._ident),None)          # a cancel that arrived after the run ended must not fire later
        if self.cancel_token.is_set():outcome=dict(cancelled=True,folder=str(self.folder))
        self.result.emit(outcome or dict(folder=str(self.folder)))


class ParametricDialog(QDialog):
    def __init__(self,host):
        super().__init__(host);self.host=host;self.worker=None;self.last_run=None;self.baseline_run=None
        self.configuration_dirty=False;self.authoritative=False
        from marine_sat_sim.experiments.models import scientific_project
        self.host_scientific_snapshot=canonical(scientific_project(host.project))
        self.config=from_project(host.project);self.catalog=generic_catalog()
        self.catalog.definitions.update(assembly_for(host.project).definitions)
        self.catalog.definitions.update({d.id:d for d in self.config.components.values()})
        self.setWindowTitle('MarineSat · Component Library & Configuration · NOT PHYSICALLY VALIDATED')
        self.resize(1440,850);layout=QVBoxLayout(self)
        self.quick_controls=QWidget();row=QHBoxLayout(self.quick_controls);row.setContentsMargins(0,0,0,0);layout.addWidget(self.quick_controls)
        self.role=QComboBox();self.role.addItems(sorted(ROLE_CATEGORY));row.addWidget(self.role)
        self.candidate=QComboBox();row.addWidget(self.candidate)
        self.buttons=[]
        def button(label,callback,target):
            b=QPushButton(label);b.clicked.connect(lambda:self.safe(callback));target.addWidget(b);self.buttons.append(b)
        button('Install Component',self.replace,row)
        self.vessel=QComboBox();layout.addWidget(self.vessel)
        from marine_sat_sim.application.visual_catalog import unreal_vessel_visual_catalog
        for label,asset in zip(('V1 — generic vessel','V2 — Research Vessel II','V3 — licensed high-detail vessel'),unreal_vessel_visual_catalog().values()):
            self.vessel.addItem('Visual vessel: '+label,asset.visual_asset_id)
        from marine_sat_sim.application.vessel_visual_selection import selected_visual
        self.vessel.setCurrentIndex(self.vessel.findData(selected_visual(self.config.project)))
        self.vessel.currentIndexChanged.connect(self.change_vessel)
        actions=QHBoxLayout();layout.addLayout(actions)
        for name,callback in [('Load',self.load),('Save',self.save),('Check',self.refresh),
                              ('Run',self.run_config),('Compare runs',self.compare),('Replay last run',self.replay),
                              ('View in Unreal',self.visualize)]:
            button(name,callback,actions)
        self.cancel_button=QPushButton('Cancel run');self.cancel_button.setObjectName('cancelConfigurationRun');self.cancel_button.clicked.connect(lambda:self.safe(self.cancel_run))
        actions.addWidget(self.cancel_button);self.show_cancel(False)
        self.tabs=QTabWidget();layout.addWidget(self.tabs)
        self.text=QPlainTextEdit();self.text.setReadOnly(True);self.tabs.addTab(self.text,'Configuration / provenance')
        results=QWidget();result_layout=QVBoxLayout(results)
        self.run_status=QLabel('No recorded run');result_layout.addWidget(self.run_status)
        self.channel_group=QComboBox();self.channel_group.addItems(['All channels','Vessel motion','Antenna / pointing','Drive / controller','Sensors'])
        result_layout.addWidget(self.channel_group);self.channel_group.currentTextChanged.connect(self.filter_channels)
        self.channels=QComboBox();result_layout.addWidget(self.channels)
        import pyqtgraph as pg
        self.plot=pg.PlotWidget();self.plot.showGrid(x=True,y=True,alpha=.2);result_layout.addWidget(self.plot)
        controls=QHBoxLayout();result_layout.addLayout(controls)
        button('Use last run as baseline',self.set_baseline,controls)
        button('Compare baseline → last run',self.compare_last,controls)
        button('Export last CSV',self.export_csv,controls)
        self.tabs.addTab(results,'Results')
        self.comparison=QTreeWidget();self.comparison.setHeaderLabels(['Parameter / metric','Baseline','Candidate'])
        self.tabs.addTab(self.comparison,'Comparison')
        self.run_metadata=QPlainTextEdit();self.run_metadata.setReadOnly(True)
        self.tabs.addTab(self.run_metadata,'Run metadata / integrity')
        self.channels.currentTextChanged.connect(self.plot_channel)
        self.role.currentTextChanged.connect(self.candidates)
        self.candidate.currentIndexChanged.connect(self.refresh);self.candidates();self.refresh()
        from .component_library import ComponentLibrary
        self.library=ComponentLibrary(self)
        self.tabs.addTab(self.library,'Component Library / Assembly');self.tabs.setCurrentWidget(self.library)
        self.quick_controls.hide()
        self.tabs.currentChanged.connect(lambda:self.quick_controls.setVisible(self.tabs.currentWidget()!=self.library))

    def safe(self,callback):
        try:callback()
        except Exception as exc:self.host.report_error('Configuration operation could not complete',exc)

    def candidates(self):
        self.candidate.clear()
        for key,d in self.catalog.definitions.items():
            if d.category==ROLE_CATEGORY[self.role.currentText()]:self.candidate.addItem(d.name,key)

    def refresh(self,*_):
        report=compatibility(self.config)
        candidate=self.catalog.definitions.get(self.candidate.currentData())
        preview=component_checks(self.config,self.role.currentText(),candidate) if candidate else None
        self.text.setPlainText('Compatibility: '+report.state+'\nNOT PHYSICALLY VALIDATED\n'+
            ev.readable_text(dict(checks=report.model_dump(mode='json'),candidate_status=preview.state if preview else None,
                           candidate_checks=preview.model_dump(mode='json') if preview else None,visual_bindings=json.loads(json.dumps(visual_bindings(self.config),default=str)),
                           scientific_fingerprint=self.config.scientific_fingerprint)))

    def replace(self):
        if self.worker and self.worker.isRunning():raise ValueError('Run active; installation is locked')
        from marine_sat_sim.parametric.assembly import compile_configuration
        updated=hot_swap(self.config,self.role.currentText(),self.catalog.definitions[self.candidate.currentData()])
        compile_configuration(updated);self.config=updated;self.activate_configuration();self.refresh()
        if hasattr(self,'library'):self.library.sync();self.library.populate()

    def change_vessel(self):
        from marine_sat_sim.application.vessel_visual_selection import set_visual
        set_visual(self.config.project,self.vessel.currentData());self.activate_configuration();self.refresh()
        if hasattr(self.host,'select_unreal_visual'):self.host.select_unreal_visual(self.vessel.currentData())

    def activate_configuration(self):
        self.configuration_dirty=True;self.authoritative=True
        strip=getattr(self.host,'active_config_strip',None)
        if strip is not None:strip.schedule()                              # the strip names this configuration, not the project's
        if hasattr(self.host,'message'):
            self.host.message('INFO','ACTIVE CONFIGURATION: Component Library. Main Run/Save now use this configuration.')

    def assert_host_unchanged(self):
        from marine_sat_sim.experiments.models import scientific_project
        if canonical(scientific_project(self.host.project))!=self.host_scientific_snapshot:
            from marine_sat_sim.application import run_manifest
            ran,now=run_manifest.conditions_label(run_manifest.build(self.config.project)),run_manifest.conditions_label(run_manifest.build(self.host.project))
            raise ValueError(f'Project science changed after opening Component Library ({ran} here, {now} in the project). Save this configuration, then reopen the project/library to explicitly rebuild it. No old configuration will run silently.')

    def save(self):
        path,_=QFileDialog.getSaveFileName(self,'Save NEW configuration','','Configuration (*.json)')
        if path:
            if Path(path).exists():raise ValueError(f'{Path(path).name} already exists: a saved configuration is never replaced. Choose a new name.')
            save_configuration(self.config,path);self.configuration_dirty=False

    def load(self):
        path,_=QFileDialog.getOpenFileName(self,'Load configuration','','Configuration (*.json)')
        if path:
            try:config=load_configuration(path)
            except (OSError,ValueError) as exc:          # pydantic's error is a ValueError: the file's name and the first line, the open configuration stays
                raise ValueError(f'{Path(path).name} is not a Component Library configuration: {str(exc).splitlines()[0]}') from exc
            self.config=config
            self.activate_configuration()
            self.catalog.definitions.update({d.id:d for d in self.config.components.values()});self.candidates()
            from marine_sat_sim.application.vessel_visual_selection import selected_visual
            self.vessel.blockSignals(True);self.vessel.setCurrentIndex(self.vessel.findData(selected_visual(self.config.project)));self.vessel.blockSignals(False)
            self.refresh()
            if hasattr(self,'library'):
                from marine_sat_sim.components.library import load_library
                self.library.records=load_library(self.catalog);self.library.sync();self.library.populate()

    def run_config(self):
        if hasattr(self.host,'require_idle'):self.host.require_idle()
        if getattr(self.host,'replay',None) is not None:
            raise ValueError('A replay is on screen: Reset it before a Component Library run, or its samples would stand under this run\'s record.')
        self.assert_host_unchanged()
        if getattr(getattr(self.host,'controller',None),'state',None) in ('RUNNING','PAUSED','PREPARING'):
            raise ValueError('Stop the existing live run before running this configuration')
        if self.worker and self.worker.isRunning():
            raise ValueError('Wait for the active run to finish')
        confirm=getattr(self.host,'confirm_pending',None)
        if confirm is not None and not confirm('LIBRARY'):return          # the one run gate: typed, unapplied toolbar edits are named, never silently dropped
        from uuid import uuid4
        parent=QFileDialog.getExistingDirectory(self,'Output parent (prefer D:)')
        if not parent:return
        self.authoritative=True
        self.worker=RunWorker(self.config,Path(parent)/('component_library_run_'+uuid4().hex[:12]),self)
        self.set_busy(True,'Disabled: configuration run in progress — wait for it to finish (Open Log shows progress)')
        run_gate.library_started(self.host,self.config)                    # the manifest of this library configuration, fixed for the whole run
        self.worker.result.connect(self.done_run);self.show_cancel(True);self.worker.start()
        self.text.setPlainText('Running existing physics engine; configuration frozen for this run…')

    def set_busy(self,busy,reason=''):
        """Every disabled control carries its reason as tooltip (control-state rule DISABLED/BUSY)."""
        for widget in self.buttons+[self.library]:
            if busy:
                if widget.property('normalTip') is None:widget.setProperty('normalTip',widget.toolTip())
                widget.setToolTip(reason);widget.setStatusTip(reason)
            else:
                widget.setToolTip(widget.property('normalTip') or '');widget.setStatusTip('')
            widget.setEnabled(not busy)

    def show_cancel(self,running):
        self.cancel_button.setEnabled(running)
        self.cancel_button.setToolTip('Stop the configuration run now; nothing it wrote is presented as a result.' if running else 'Disabled: no configuration run is active.')
    def cancel_run(self):
        if not (self.worker and self.worker.isRunning()):raise ValueError('No configuration run is active')
        self.worker.cancel();self.cancel_button.setEnabled(False);self.cancel_button.setToolTip('Disabled: cancellation requested.')
        self.text.setPlainText('Cancelling the configuration run…')
        if hasattr(self.host,'message'):self.host.message('INFO','Component Library run: cancellation requested.')
    def done_run(self,result):
        self.set_busy(False);self.show_cancel(False)
        if result.get('cancelled'):
            run_gate.library_finished(self.host,result.get('folder'),run_gate.STOPPED)
            self.text.setPlainText(f"Configuration run CANCELLED by the operator. No result was kept: {Path(result['folder']).name} holds an incomplete run (its manifest.json says FAILED) and is not a result, so it cannot be replayed, compared or exported from here.")
            if hasattr(self.host,'message'):self.host.message('WARNING','Component Library run CANCELLED: no result.')
            return
        run_gate.library_finished(self.host,result.get('folder') or (self.worker.folder if self.worker else None),'ERROR' if 'error' in result else 'COMPLETED')
        if 'error' in result:
            self.text.setPlainText('Configuration run failed. Correct the input or output location and retry. Details: Open Log.')
            lines=[line for line in str(result['error']).splitlines() if line.strip()]          # the worker sends a traceback: its last line is the reason
            self.host.report_error('Configuration run failed',ValueError(lines[-1].strip() if lines else 'the run ended with no reason'))
            return
        if 'folder' in result:
            self.last_run=Path(result['folder']);self.show_results()
        self.text.setPlainText(ev.readable_text(result))

    @staticmethod
    def require_run_folder(folder):
        """A Component Library run folder, or the reason it is not one. compare_runs and verify_run would only say that a file is missing."""
        missing=[name for name in ('manifest.json','manifest.sha256','configuration.json','results.csv') if not (Path(folder)/name).is_file()]
        if missing:raise ValueError(f'{Path(folder).name} is not a Component Library run folder: {", ".join(missing)} missing. Choose a folder this window wrote (component_library_run_…; runs of earlier versions are named next8_…).')

    def compare(self):
        a=QFileDialog.getExistingDirectory(self,'Baseline run directory')
        if not a:return
        b=QFileDialog.getExistingDirectory(self,'Modified run directory')
        if b:
            self.require_run_folder(a);self.require_run_folder(b)
            self.show_comparison(compare_runs(a,b))

    def show_results(self):
        from marine_sat_sim.application.replay import Replay
        manifest=verify_run(self.last_run)
        self.rows=Replay.load(self.last_run/'results.csv').rows
        self.run_status.setText('Integrity VERIFIED · '+manifest['run_id']+' · NOT PHYSICALLY VALIDATED')
        inputs=manifest['effective_model_inputs']
        self.run_metadata.setPlainText(ev.readable_text(dict(run_id=manifest['run_id'],integrity='VERIFIED',
            configuration_sha256=manifest['configuration_sha256'],scientific_fingerprint=manifest['scientific_fingerprint'],
            epoch_utc=manifest['epoch_utc'],solver=manifest['solver'],seeds=manifest['sensors'],
            installed_components=manifest['components'],output_hashes=manifest['outputs'],
            datasets=manifest['generated_hydrodynamic_dataset'],
            waves=inputs['waves'],wind=inputs['wind'],satellite=inputs['satellite'],
            rf_link_margin='NOT_IMPLEMENTED',validation=manifest['validation'])))
        self.channels.clear();self.channels.addItems(list(self.rows[0]))
        self.channels.setCurrentText('pointing_error_deg');self.tabs.setCurrentIndex(1)

    def filter_channels(self,*_):
        if not getattr(self,'rows',None):return
        patterns={'Vessel motion':('vessel','surge','sway','heave','roll','pitch','yaw'),
            'Antenna / pointing':('antenna','pointing','azimuth','elevation'),
            'Drive / controller':('motor','current','torque','voltage','controller','rotor'),
            'Sensors':('imu','encoder','measured','sensor','noise')}
        terms=patterns.get(self.channel_group.currentText())
        names=[k for k in self.rows[0] if terms is None or any(t in k for t in terms)]
        self.channels.clear();self.channels.addItems(names)

    def plot_channel(self,channel):
        if not channel or not getattr(self,'rows',None):return
        from marine_sat_sim.application.service import unit_for
        self.plot.clear();self.plot.setLabel('bottom','Simulation time',units='s')
        self.plot.setLabel('left',channel,units=unit_for(channel))
        self.plot.plot([r['time_s'] for r in self.rows],[float(r[channel]) for r in self.rows],pen='#36baff')

    def set_baseline(self):
        if self.last_run is None:raise ValueError('Run baseline first')
        verify_run(self.last_run);self.baseline_run=self.last_run
        self.run_status.setText('Baseline selected: '+self.last_run.name)

    def compare_last(self):
        if self.baseline_run is None or self.last_run is None:raise ValueError('Select a baseline and complete a candidate run')
        self.show_comparison(compare_runs(self.baseline_run,self.last_run))

    def show_comparison(self,result):
        self.comparison.clear()
        changes=QTreeWidgetItem(self.comparison,['Configuration changes'])
        for item in result['configuration_diff']:
            QTreeWidgetItem(changes,[item['path'],str(item['before']),str(item['after'])])
        metrics=QTreeWidgetItem(self.comparison,['Modeled response · no winner/optimization claim'])
        for channel,values in result['metrics'].items():
            node=QTreeWidgetItem(metrics,[channel])
            for key,value in values.items():
                if key.startswith('baseline_'):
                    suffix=key.removeprefix('baseline_')
                    QTreeWidgetItem(node,[suffix,f'{value:.8g}',f"{values['modified_'+suffix]:.8g}"])
        for key,reason in result['unavailable'].items():QTreeWidgetItem(self.comparison,[key,reason])
        self.comparison.expandToDepth(0);self.tabs.setCurrentIndex(2)

    def export_csv(self):
        if self.last_run is None:raise ValueError('Complete a run first')
        verify_run(self.last_run)
        path,_=QFileDialog.getSaveFileName(self,'Export NEW CSV','','CSV (*.csv)')
        if path:
            target=Path(path)
            if target.exists():raise ValueError(f'{target.name} already exists: an export is never replaced. Choose a new name.')
            if not target.parent.is_dir():raise ValueError(f'Export: the folder {target.parent} does not exist')
            with target.open('xb') as stream:stream.write((self.last_run/'results.csv').read_bytes())

    def visualize(self):
        self.replay();self.hide()
        try:self.host.connect_visualizer_for_replay()
        except Exception:
            self.show();raise

    def replay(self):
        if self.last_run is None:raise ValueError('Complete a run first')
        self.host.load_replay(self.last_run/'results.csv')

    def reject(self):
        if self.worker and self.worker.isRunning():
            QMessageBox.information(self,'Run active','Wait for the run to finish before closing.');return
        super().reject()


def open_parametric(host):
    if host.controller.state in host.controller.ACTIVE:raise ValueError('Stop the current scientific run before configuring NEXT-8')
    dialog=getattr(host,'_parametric_dialog',None)
    if dialog is None:dialog=ParametricDialog(host);host._parametric_dialog=dialog
    dialog.show();dialog.raise_()
