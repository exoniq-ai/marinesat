"""Native experiment workspace. Physics always runs outside the GUI process."""
import json
import threading
from pathlib import Path
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt,QTimer
from PySide6.QtWidgets import (QWidget,QDialog,QVBoxLayout,QHBoxLayout,QFormLayout,QLabel,QLineEdit,
    QPlainTextEdit,QPushButton,QTabWidget,QTableWidget,QTableWidgetItem,QComboBox,QSpinBox,QDoubleSpinBox,
    QCheckBox,QMessageBox,QFileDialog,QDialogButtonBox,QSplitter,QListWidget,QListWidgetItem,QAbstractItemView,QStyledItemDelegate,QHeaderView)
from marine_sat_sim.experiments.models import (ExperimentDefinition,ScenarioDefinition,RunConfiguration,
    ParameterSweep,SeedPolicy,AnalysisWindow,ComponentReference,ComparisonDefinition,PARAMETERS,default_metrics,preview)
from marine_sat_sim.experiments.store import Store
from marine_sat_sim.experiments.runner import BatchRunner,compare_reproduction
from marine_sat_sim.experiments.metrics import aggregate,compare
from marine_sat_sim.experiments.export import export_experiment
from marine_sat_sim.application.service import STATUS,unit_for

RAN_FIELDS={'pid.Kp':('pid',0,'kp'),'pid.Ki':('pid',0,'ki'),'pid.Kd':('pid',0,'kd'),'gearbox.ratio':('axes',0,'gearbox','ratio')}          # path -> where metadata.json configuration holds what ran
RAN_FIELDS.update({f'{axis}_motor.{key}':('axes',index,'motor',field) for index,axis in enumerate(('az','el')) for key,field in (('R','resistance_ohm'),('L','inductance_H'),('B','damping_Nm_s'),('K','kt_Nm_A'))})
NOT_RECORDED='NOT RECORDED'


def configuration_differences_text(left,right):
    """Exact input differences of two frozen configurations, baseline → candidate: experiment overrides and scenario fields. '' with none."""
    lines=[f'  {key}: {left.overrides.get(key,"not set")} → {right.overrides.get(key,"not set")}' for key in sorted(set(left.overrides)|set(right.overrides)) if left.overrides.get(key)!=right.overrides.get(key)]
    a,b=left.scenario.model_dump(),right.scenario.model_dump()
    lines+=[f'  scenario.{key}: {a[key]} → {b[key]}' for key in sorted(a) if key not in ('id','name') and a[key]!=b.get(key)]
    return ('OVERRIDE AND SCENARIO DIFFERENCES (baseline → candidate)\n'+'\n'.join(lines)) if lines else ''


def varying_overrides(records):
    """The overrides that tell the configurations of these records apart."""
    return sorted(key for key in {k for r in records for k in r.overrides} if len({r.overrides.get(key) for r in records})>1)


SHOWN_SCENARIO={'scenario.hs_m','scenario.tp_s','scenario.heading_rad'}          # columns of their own in the run queue


def swept_columns(records):
    """(path, unit) of every parameter that differs between the runs and has no column of its own: varying overrides and varying scenario fields. Unit UNKNOWN when the path has none."""
    paths=list(varying_overrides(records))
    for path in PARAMETERS:
        if path.startswith('scenario.') and path not in SHOWN_SCENARIO and path not in paths and len({getattr(r.scenario,path.split('.',1)[1],None) for r in records})>1:paths.append(path)
    return [(path,PARAMETERS[path].unit if path in PARAMETERS else 'UNKNOWN') for path in paths]


def swept_value(record,path):
    """The value this run was given for a swept parameter; None when the run does not set it."""
    if path in record.overrides:return record.overrides[path]
    return getattr(record.scenario,path.split('.',1)[1],None) if path.startswith('scenario.') else None


def button(text,layout,callback):
    b=QPushButton(text);layout.addWidget(b);b.clicked.connect(callback);return b


def numeric(value,low,high,decimals=3):
    from .numbers import DecimalSpinBox
    box=DecimalSpinBox();box.setDecimals(decimals);box.setRange(low,high);box.setValue(value);return box


class NumericDelegate(QStyledItemDelegate):
    def displayText(self,value,locale):
        return f'{value:.6g}' if isinstance(value,float) else str(value)


class NumberItem(QTableWidgetItem):
    """A table number: six significant digits in the locale's own format on screen, the full value in UserRole+1, and the sort follows the value."""
    def __init__(self,value):
        from PySide6.QtCore import QLocale
        super().__init__(QLocale().toString(float(value),'g',6) if isinstance(value,float) else str(value))
        self.setData(Qt.ItemDataRole.UserRole+1,value)
    def __lt__(self,other):
        mine,theirs=self.data(Qt.ItemDataRole.UserRole+1),other.data(Qt.ItemDataRole.UserRole+1)
        return mine<theirs if mine is not None and theirs is not None else super().__lt__(other)


def scenario_from_project(project):
    """First ScenarioDefinition seeded from the project's ocean / wind / satellite components and the
    heading overrides the interactive Run would use (A1-12). Returns (scenario, note). When a project
    value lies outside the experiment parameter range the static defaults are kept and the note says so;
    nothing is clamped silently."""
    values={c.type:dict(c.parameters) for c in project.graph.components}
    ocean=values.get('ocean',{});wind=values.get('wind',{});satellite=values.get('satellite',{})
    overrides=dict(project.experiment_overrides)
    data={}
    for key,source,field in (('hs_m',ocean,'hs_m'),('tp_s',ocean,'tp_s'),('gamma',ocean,'gamma'),
                             ('wind_speed_m_s',wind,'speed'),('satellite_longitude_deg',satellite,'longitude_deg')):
        if field in source:data[key]=float(source[field])
    data['duration_s']=float(project.duration_s)
    if 'scenario.heading_rad' in overrides:data['heading_rad']=float(overrides['scenario.heading_rad'])
    if 'scenario.wind_heading_rad' in overrides:data['wind_heading_rad']=float(overrides['scenario.wind_heading_rad'])
    data['name']=f'{project.name} · current project inputs'[:120]
    try:
        return ScenarioDefinition(**data),'Scenario 1 seeded from the current project (ocean Hs/Tp/gamma, wind speed + heading, satellite, duration).'
    except Exception as exc:  # pydantic range violation: keep the static defaults, say so
        fields=', '.join(str(e['loc'][0]) for e in exc.errors()) if hasattr(exc,'errors') else str(exc).splitlines()[0]
        return ScenarioDefinition(),f'Scenario 1 uses static defaults: project values outside the experiment range ({fields}). Edit the table explicitly.'


def baseline_from_project(project):
    """Frozen baseline whose overrides are the project's own experiment overrides (A1-01): wind heading,
    prescribed heading manoeuvre, gearbox ratio and pid.* edits are carried into every batch run exactly
    as the interactive Run would use them."""
    return RunConfiguration(project=project.model_copy(deep=True),overrides=dict(project.experiment_overrides),
        component_references=[ComponentReference(component_id=c.id) for c in project.graph.components])


def experiment_from_project(project):
    scenario,note=scenario_from_project(project)
    return ExperimentDefinition(baseline=baseline_from_project(project),scenarios=[scenario]),note


def batch_refusal(*projects,name='BATCH'):
    """Why a batch cannot represent these projects, else None. The batch runner compiles the project alone: a DRIVE DESIGN record or
    ADVANCED ENGINEERING MODE would be dropped silently and the runs would carry the baseline drive under a design's name."""
    from marine_sat_sim.drive_design.apply import active_record
    from .advanced import ADVANCED,stored
    dropped=[]
    if any(active_record(project) for project in projects):dropped.append('the DRIVE DESIGN record')
    if any(stored(project)['mode']==ADVANCED for project in projects):dropped.append('ADVANCED ENGINEERING MODE')
    if not dropped:return None
    return name+' REFUSED: batch runs do not apply '+' or '.join(dropped)+' and would run the baseline drive. REVERT TO BASELINE and select HISTORICAL, recreate the experiment, or use Run.'


class ExperimentWizard(QDialog):
    def __init__(self,project,parent=None,definition=None):
        super().__init__(parent);self.setWindowTitle('New experiment — explicit scientific inputs');self.resize(950,680)
        self.project=project;self.scenario_note='';cloned=definition is not None
        if definition is None:definition,self.scenario_note=experiment_from_project(project)
        self.base=definition
        self.definition=None;layout=QVBoxLayout(self)
        layout.addWidget(QLabel('SYNTHETIC DATA  /  PHYSICAL VALIDATION PENDING  /  Fixed RK4 dt = 0.002 s'))
        self.tabs=QTabWidget();layout.addWidget(self.tabs)
        def page(label):
            widget=QWidget();form=QFormLayout(widget);self.tabs.addTab(widget,label);return form
        general=page('1 General');self.name=QLineEdit(self.base.name);self.question=QPlainTextEdit(self.base.research_question)
        self.notes=QPlainTextEdit(self.base.notes)
        general.addRow('Name',self.name);general.addRow('Research question (metadata only)',self.question);general.addRow('Notes',self.notes)
        baseline=page('2 Baseline');baseline.addRow(QLabel(('Frozen copy from the cloned experiment, not the open project: ' if cloned else 'Frozen copy of current engineering project: ')+self.base.baseline.project.name))
        baseline.addRow(QLabel('21 synthetic components · existing one-way coupled antenna\nCummins 0.02 s → RK4 0.002 s → sensors/PID 0.01 s\nNo real component catalog or physical calibration.'))
        carried=self.base.baseline.overrides
        baseline_text=QPlainTextEdit(json.dumps(carried,indent=2));baseline_text.setReadOnly(True);baseline_text.setObjectName('baselineOverrides')
        baseline.addRow('Existing system overrides',baseline_text)
        carried_label=QLabel(('Carried into EVERY batch run (same inputs as the interactive Run): '+', '.join(sorted(carried))) if carried
            else 'No system overrides on the current project: batch runs use the project graph values only.')
        carried_label.setWordWrap(True);carried_label.setObjectName('carriedOverrides');baseline.addRow(carried_label)
        dropped=sorted(set(project.experiment_overrides)-set(carried))
        if dropped:
            warn=QLabel('NOT carried (baseline frozen earlier): '+', '.join(dropped));warn.setWordWrap(True);warn.setStyleSheet('color:#efb46a');baseline.addRow(warn)
        from marine_sat_sim.application.visual_catalog import unreal_vessel_visual_catalog
        from marine_sat_sim.application.vessel_visual_selection import selected_visual
        self.unreal_visual=QComboBox()
        for identity,asset in unreal_vessel_visual_catalog().items():self.unreal_visual.addItem(identity,asset.visual_asset_id)
        self.unreal_visual.setCurrentIndex(self.unreal_visual.findData(selected_visual(self.base.baseline.project)))
        baseline.addRow('Unreal vessel · VISUAL_ONLY / NON_GEOMETRY_MATCHED',self.unreal_visual)
        from marine_sat_sim.application.antenna_visual_selection import catalog, selected_visual as selected_antenna, radome_visible
        self.unreal_antenna=QComboBox()
        for identity,label in catalog().items():self.unreal_antenna.addItem(label,identity)
        self.unreal_antenna.setCurrentIndex(self.unreal_antenna.findData(selected_antenna(self.base.baseline.project)))
        baseline.addRow('Unreal antenna · VISUAL_ONLY',self.unreal_antenna)
        self.unreal_radome=QComboBox()
        self.unreal_radome.addItem('Engineering · exposed',False);self.unreal_radome.addItem('Marine radome · opaque',True)
        self.unreal_radome.setCurrentIndex(int(radome_visible(self.base.baseline.project)))
        baseline.addRow('Antenna presentation (no RF effect)',self.unreal_radome)
        scenario=page('3 Scenarios')
        self.scenarios=QTableWidget(0,8);self.scenarios.setHorizontalHeaderLabels(['Name','Hs [m]','Tp [s]','Gamma','Heading [deg]','Wind [m/s]','GEO [deg]','Duration [s]'])
        scenario.addRow(self.scenarios)
        for s in self.base.scenarios:self.add_scenario(s)
        b=QPushButton('Add scenario');b.clicked.connect(lambda:self.add_scenario(scenario_from_project(self.project)[0]));scenario.addRow(b)
        wind_heading=', '.join(f'{np.rad2deg(s.wind_heading_rad):.0f}°' for s in self.base.scenarios) or '45°'
        scenario_note=QLabel((self.scenario_note+'\n' if self.scenario_note else '')+
            f'Wind propagation heading per scenario: {wind_heading} (scenario metadata; project wind heading override seeds scenario 1). Initial state: acquired fixture alignment.\nHeading sweep uses heading-independent mathematical oscillators, NOT hull-direction sensitivity.')
        scenario_note.setWordWrap(True);scenario_note.setObjectName('scenarioNote');scenario.addRow(scenario_note)
        sweeps=page('4 Sweeps');self.sweeps=QTableWidget(0,3);self.sweeps.setHorizontalHeaderLabels(['Parameter / SI unit','Mode','Values or start; stop; count (";" separates, "," is a decimal)'])
        self.sweeps.setColumnWidth(0,340);self.sweeps.setColumnWidth(1,100)
        self.sweeps.horizontalHeader().setStretchLastSection(True);sweeps.addRow(self.sweeps)
        for s in self.base.sweeps:self.add_sweep(s)
        bar=QHBoxLayout();sweeps.addRow(bar);button('Add sweep',bar,lambda:self.add_sweep());button('Remove selected',bar,lambda:self.sweeps.removeRow(self.sweeps.currentRow()))
        seeds=page('5 Seeds');self.seed_mode=QComboBox();self.seed_mode.addItems(['FIXED','SEQUENTIAL','EXPLICIT','REPLICATES']);self.seed_mode.setCurrentText(self.base.seed_policy.mode)
        self.seed_base=QSpinBox();self.seed_base.setRange(0,2**31-1);self.seed_base.setValue(self.base.seed_policy.base)
        self.seed_count=QSpinBox();self.seed_count.setRange(1,10000);self.seed_count.setValue(self.base.seed_policy.count)
        self.seed_list=QLineEdit(', '.join(map(str,self.base.seed_policy.seeds)));self.paired=QCheckBox('Paired / common random numbers');self.paired.setChecked(self.base.seed_policy.common_random_numbers)
        seeds.addRow('Policy',self.seed_mode);seeds.addRow('Base seed',self.seed_base);seeds.addRow('Count',self.seed_count);seeds.addRow('Explicit seeds',self.seed_list);seeds.addRow(self.paired)
        seeds.addRow(QLabel('Seed policy controls wave phases. Sensor noise retains fixed seeds 101–105.\nRepeated seeds are rejected; they are not independent samples.'))
        outputs=page('6 Outputs');self.channels=QLineEdit(', '.join(self.base.output_channels));outputs.addRow('Export/overlay channels (empty = all)',self.channels)
        outputs.addRow(QLabel('FULL RAW: every successful run retains all channels at solver resolution.\nChannel selection limits exported telemetry, never original raw data.'))
        metrics=page('7 Metrics');self.metric_selector_list=QListWidget();selected={m.id for m in self.base.metrics}
        self.available_metrics={m.id:m for m in default_metrics()}
        self.available_metrics.update({m.id:m for m in self.base.metrics})
        for m in self.available_metrics.values():
            item=QListWidgetItem(f'{m.id} [{m.unit}]');item.setData(Qt.ItemDataRole.UserRole,m.id);item.setCheckState(Qt.CheckState.Checked if m.id in selected else Qt.CheckState.Unchecked);self.metric_selector_list.addItem(item)
        metrics.addRow(self.metric_selector_list);self.window=QCheckBox('User-defined analysis window');self.window.setChecked(self.base.analysis_window.start_s is not None)
        self.start=numeric(self.base.analysis_window.start_s or 0,0,120);self.end=numeric(self.base.analysis_window.end_s or 20,.002,120)
        metrics.addRow(self.window);metrics.addRow('Start [s]',self.start);metrics.addRow('End [s]',self.end)
        review=page('8 Review');self.threshold=QSpinBox();self.threshold.setRange(1,10000);self.threshold.setValue(self.base.safety_threshold)
        review.addRow('Large-batch confirmation threshold',self.threshold);self.review=QPlainTextEdit();self.review.setReadOnly(True);review.addRow(self.review)
        refresh=QPushButton('Validate and preview count');refresh.clicked.connect(self.show_review);review.addRow(refresh)
        self.tabs.currentChanged.connect(lambda i:self.show_review() if i==7 else None)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Save|QDialogButtonBox.StandardButton.Cancel)
        buttons.button(QDialogButtonBox.StandardButton.Save).setText('Create frozen experiment');buttons.accepted.connect(self.submit);buttons.rejected.connect(self.reject);layout.addWidget(buttons)

    def add_scenario(self,s):
        i=self.scenarios.rowCount();self.scenarios.insertRow(i)
        for j,v in enumerate([s.name,s.hs_m,s.tp_s,s.gamma,np.rad2deg(s.heading_rad),s.wind_speed_m_s,s.satellite_longitude_deg,s.duration_s]):
            item=QTableWidgetItem(str(v));self.scenarios.setItem(i,j,item)
        self.scenarios.item(i,0).setData(Qt.ItemDataRole.UserRole,s.model_dump())

    def add_sweep(self,s=None):
        i=self.sweeps.rowCount();self.sweeps.insertRow(i);path=QComboBox()
        for key,p in PARAMETERS.items():path.addItem(f'{key} [{p.unit}]',key)
        mode=QComboBox();mode.addItems(['LIST','LINEAR','LOG'])
        if s:path.setCurrentIndex(path.findData(s.path));mode.setCurrentText(s.mode)
        values='; '.join(map(str,s.values if s.mode=='LIST' else [s.start,s.stop,s.count])) if s else '0.3; 1.0; 2.0'
        self.sweeps.setCellWidget(i,0,path);self.sweeps.setCellWidget(i,1,mode);self.sweeps.setItem(i,2,QTableWidgetItem(values))

    def collect(self):
        data=self.base.model_dump();data.update(name=self.name.text().strip(),research_question=self.question.toPlainText(),notes=self.notes.toPlainText(),sweeps=[],scenarios=[])
        if not data['name']:raise ValueError('Experiment name required')
        for i in range(self.scenarios.rowCount()):
            values=[self.scenarios.item(i,j).text() for j in range(8)]
            s=dict(self.scenarios.item(i,0).data(Qt.ItemDataRole.UserRole))
            def number(column):
                from .numbers import parse_decimal
                try:return parse_decimal(values[column])
                except ValueError as exc:raise ValueError(f'Scenario {i+1}, {self.scenarios.horizontalHeaderItem(column).text()}: {exc}') from None
            s.update(name=values[0],hs_m=number(1),tp_s=number(2),gamma=number(3),heading_rad=float(np.deg2rad(number(4))),
                wind_speed_m_s=number(5),satellite_longitude_deg=number(6),duration_s=number(7))
            data['scenarios'].append(s)
        for i in range(self.sweeps.rowCount()):
            from .numbers import parse_list
            path=self.sweeps.cellWidget(i,0).currentData();mode=self.sweeps.cellWidget(i,1).currentText();values=parse_list(self.sweeps.item(i,2).text(),f'Sweep {i+1} ({path})')
            if mode=='LIST':s=ParameterSweep(path=path,values=values)
            else:
                if len(values)!=3 or int(values[2])!=values[2]:raise ValueError('Range needs start, stop, integer count')
                s=ParameterSweep(path=path,mode=mode,start=values[0],stop=values[1],count=int(values[2]))
            data['sweeps'].append(s.model_dump())
        data['seed_policy']=SeedPolicy(mode=self.seed_mode.currentText(),base=self.seed_base.value(),count=self.seed_count.value(),
            seeds=[int(v.strip()) for v in self.seed_list.text().split(',') if v.strip()],common_random_numbers=self.paired.isChecked()).model_dump()
        data['analysis_window']=AnalysisWindow(start_s=self.start.value(),end_s=self.end.value()).model_dump() if self.window.isChecked() else AnalysisWindow().model_dump()
        data['output_channels']=[v.strip() for v in self.channels.text().split(',') if v.strip()]
        data['metrics']=[self.available_metrics[self.metric_selector_list.item(i).data(Qt.ItemDataRole.UserRole)].model_dump() for i in range(self.metric_selector_list.count()) if self.metric_selector_list.item(i).checkState()==Qt.CheckState.Checked]
        data['safety_threshold']=self.threshold.value()
        definition=ExperimentDefinition.model_validate(data)
        from marine_sat_sim.application.vessel_visual_selection import set_visual
        set_visual(definition.baseline.project,self.unreal_visual.currentData())
        from marine_sat_sim.application.antenna_visual_selection import set_visual as set_antenna, set_radome
        set_antenna(definition.baseline.project,self.unreal_antenna.currentData())
        set_radome(definition.baseline.project,self.unreal_radome.currentData())
        preview(definition);return definition

    def show_review(self):
        try:
            e=self.collect();p=preview(e);self.review.setPlainText(f'{p.configurations} configurations × {p.seeds_per_configuration} seeds = {p.total_runs} runs\nTotal simulated duration: {p.simulated_seconds:g} s\nWorkers: 1 (isolated headless process per run)\nLarge-batch confirmation: {p.requires_confirmation}\n\n'+e.model_dump_json(indent=2))
        except Exception as exc:self.review.setPlainText(str(exc))

    def submit(self):
        try:self.definition=self.collect();self.accept()
        except Exception as exc:QMessageBox.warning(self,'Invalid experiment',str(exc))


class ExperimentsWidget(QWidget):
    def __init__(self,main,root):
        super().__init__();self.main=main;self.root=Path(root);self.store=None;self.runner=None;self.records=[];self.metric_cache={};self.signature=None;self.export_thread=None
        layout=QVBoxLayout(self);heading=QLabel('EXPERIMENTS  /  Scenario → configuration → raw data → statistics');heading.setStyleSheet('font-size:18px;font-weight:600');layout.addWidget(heading)
        layout.addWidget(QLabel('SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY · PHYSICAL VALIDATION PENDING · VISUAL FIDELITY OPEN'))
        from .workstation import FlowLayout
        bar=FlowLayout();layout.addLayout(bar)
        self.buttons={}
        for label,callback in [('New experiment',self.new),('Open',self.open),('Clone',self.clone),('Start / resume missing',self.start_batch),('Pause queue',self.pause),('Resume queue',self.resume),('Cancel pending',lambda:self.cancel(False)),('Cancel active + pending',lambda:self.cancel(True))]:
            self.buttons[label]=button(label,bar,lambda checked=False,fn=callback:self.safe(fn))
        self.progress=QLabel('No experiment loaded. Create an experiment from the current project or open experiment.json.');layout.addWidget(self.progress)
        self.tabs=QTabWidget();layout.addWidget(self.tabs,1)
        queue=QWidget();ql=QVBoxLayout(queue);self.filter=QLineEdit();self.filter.setPlaceholderText('Filter run ID, seed, status or configuration');self.filter.textChanged.connect(self.filter_rows);ql.addWidget(self.filter)
        self.table=QTableWidget(0,9);self.table.setHorizontalHeaderLabels(['Run','Hs\n[m]','Tp\n[s]','Heading\n[deg]','Seed','Status','Pointing RMS\n[deg]','AZ current RMS\n[A]','Config hash'])
        self.table.setItemDelegate(NumericDelegate(self.table));self.table.setAlternatingRowColors(True)
        for index,width in enumerate([110,65,65,85,70,100,125,130,125]):self.table.setColumnWidth(index,width)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows);self.table.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection);self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSortingEnabled(True);self.table.itemSelectionChanged.connect(self.show_detail);self.table.horizontalHeader().setStretchLastSection(True);ql.addWidget(self.table)
        actions=FlowLayout();ql.addLayout(actions)
        for label,fn in [('Open selected in replay',self.replay),('Overlay selected (max 4)',self.overlay),('Reproduce selected',self.reproduce),('Retry failed/cancelled',self.retry),('Export CSV + MAT',self.export)]:button(label,actions,lambda checked=False,f=fn:self.safe(f))
        self.tabs.addTab(queue,'Run queue / results')
        self.detail=QPlainTextEdit();self.detail.setReadOnly(True);self.tabs.addTab(self.detail,'Run detail')
        plots=QWidget();pl=QVBoxLayout(plots);pb=QHBoxLayout();pl.addLayout(pb)
        self.x=QComboBox();self.y=QComboBox();self.metric_selector=QComboBox();self.kind=QComboBox();self.kind.addItems(['Scatter','Line','Error bars','Box plot','Response map'])
        self.x.addItems(list(PARAMETERS));self.y.addItems(list(PARAMETERS));self.y.setCurrentText('scenario.tp_s')
        for label,box in [('X',self.x),('Y (response map)',self.y),('Metric',self.metric_selector),('Plot',self.kind)]:pb.addWidget(QLabel(label));pb.addWidget(box)
        button('Draw',pb,lambda:self.safe(self.draw));self.plot=pg.PlotWidget(background='#101c29');pl.addWidget(self.plot);self.plot_note=QLabel('No interpolation. Missing configurations are not filled.');pl.addWidget(self.plot_note);self.tabs.addTab(plots,'Experiment plots')
        comparison=QWidget();cl=QVBoxLayout(comparison);cb=QHBoxLayout();cl.addLayout(cb);self.baseline=QComboBox();self.candidate=QComboBox()
        cb.addWidget(QLabel('Baseline A'));cb.addWidget(self.baseline);cb.addWidget(QLabel('Candidate B'));cb.addWidget(self.candidate)
        button('Paired comparison B − A',cb,lambda:self.safe(self.comparison));self.comparison_text=QPlainTextEdit();self.comparison_text.setReadOnly(True);cl.addWidget(self.comparison_text);self.tabs.addTab(comparison,'Comparison')
        overlay_page=QWidget();ol=QVBoxLayout(overlay_page);ob=QHBoxLayout();ol.addLayout(ob);self.channel=QLineEdit('pointing_error_deg');self.channel_label=QLabel();ob.addWidget(self.channel_label);ob.addWidget(self.channel);self.channel.textChanged.connect(self.show_channel_unit);self.show_channel_unit()
        button('Overlay selected runs',ob,lambda:self.safe(self.overlay));self.time_plot=pg.PlotWidget(background='#101c29');self.time_plot.addLegend();ol.addWidget(self.time_plot);self.tabs.addTab(overlay_page,'Time-series overlay')
        self.events=QPlainTextEdit();self.events.setReadOnly(True);self.events.setMaximumHeight(85);layout.addWidget(self.events)
        self.ensemble_table=QTableWidget(0,9);self.ensemble_table.setHorizontalHeaderLabels(['Configuration','Metric / unit','n','Failed','Mean','Std','CI 95% low','CI 95% high','Contributing run IDs'])
        self.ensemble_table.setItemDelegate(NumericDelegate(self.ensemble_table));self.ensemble_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.ensemble_table.setSortingEnabled(True);self.ensemble_table.horizontalHeader().setStretchLastSection(True)
        self.tabs.addTab(self.ensemble_table,'Ensemble statistics')
        self.timer=QTimer(self);self.timer.setInterval(300);self.timer.timeout.connect(self.poll);self.timer.start()

    def show_channel_unit(self,*_):
        """The raw channel's unit beside its name (the name carries it as a suffix; a name without a recognised suffix has no stated unit)."""
        key=self.channel.text().strip();unit=unit_for(key) if key else ''
        self.channel_label.setText('Raw channel ['+(unit if unit and unit!='bool' else 'unit UNKNOWN')+']')
    @property
    def active(self):return bool(self.runner and self.runner.active)
    def safe(self,fn):
        try:return fn()
        except Exception as exc:self.main.report_error('Experiment operation could not complete',exc)
    def idle(self):
        self.main.require_idle()
    def new(self):
        self.idle();wizard=ExperimentWizard(self.main.project,self)
        if wizard.exec()==QDialog.DialogCode.Accepted:self.create(wizard.definition)
    def create(self,definition):
        self.idle();plan=preview(definition)
        confirmed=not plan.requires_confirmation
        if not confirmed:confirmed=QMessageBox.question(self,'Large batch',f'Create {plan.total_runs} runs ({plan.simulated_seconds:g} simulated seconds)?')==QMessageBox.StandardButton.Yes
        if not confirmed:return
        parent=self.main.project_path.parent/'experiments' if self.main.project_path else self.root
        self.install(Store.create(parent,definition,confirmed=True))
        if self.main.project_path:
            ref=(self.store.folder/'experiment.json').relative_to(self.main.project_path.parent).as_posix()
            if ref not in self.main.project.experiment_references:self.main.project.experiment_references.append(ref);self.main.mark_dirty()
    def install(self,store):
        self.idle();self.store=store;self.runner=BatchRunner(store);self.signature=None
        if hasattr(self.main,'refresh_scientific_composition'):
            self.main.refresh_scientific_composition(store.experiment.baseline.project)
        self.metric_selector.clear()
        for m in store.experiment.metrics:self.metric_selector.addItem(f'{m.id} [{m.unit}]',m.id)
        index=self.metric_selector.findData('pointing_error_deg__rms')
        if index>=0:self.metric_selector.setCurrentIndex(index)
        self.events.appendPlainText('Opened '+str(store.folder));self.poll()
    def open(self):
        self.idle()
        start=str(self.main.project_path.parent) if self.main.project_path else str(self.root)
        path,_=QFileDialog.getOpenFileName(self,'Open experiment',start,'Experiment definition (experiment.json)')
        if path:self.install(Store(Path(path).parent))
    def clone(self):
        if not self.store:raise ValueError('Open an experiment first')
        self.idle();wizard=ExperimentWizard(self.main.project,self,self.store.experiment.clone())
        if wizard.exec()==QDialog.DialogCode.Accepted:self.create(wizard.definition)
    def may_start(self):
        """Every refusal of a batch, then the gate. False = the gate was cancelled."""
        self.main.require_editable()
        workspace=getattr(self.main,'components_workspace',None)
        if workspace and workspace.comparison_job and workspace.comparison_job.active:raise ValueError('Wait for or cancel the component comparison before starting another batch')
        if not self.runner:raise ValueError('Create or open an experiment first')
        if self.main.controller.thread and self.main.controller.thread.is_alive():raise ValueError('Stop the interactive run before starting a batch')
        refusal=batch_refusal(self.main.project,self.store.experiment.baseline.project)
        if refusal:raise ValueError(refusal)
        confirm=getattr(self.main,'confirm_pending',None)
        return confirm is None or confirm('BATCH')
    def start_batch(self):
        if ExperimentsWidget.may_start(self):ExperimentsWidget.launch(self)
    def launch(self):
        self.runner.start();self.events.appendPlainText('Batch started: one isolated physics process; no 3D rendering per run.')
    def pause(self):
        if self.runner:self.runner.pause();self.events.appendPlainText('Queue paused. Active run finishes; no new run starts.')
    def resume(self):
        if self.runner:self.runner.resume()
    def cancel(self,active):
        if self.runner:self.runner.cancel(active)
    def selected(self):
        ids={self.table.item(index.row(),0).data(Qt.ItemDataRole.UserRole) for index in self.table.selectionModel().selectedRows()}
        return [r for r in self.records if r.run_id in ids]
    def single(self):
        selected=self.selected()
        if len(selected)!=1:raise ValueError('Select exactly one run')
        return selected[0]
    def show_detail(self):
        chosen=self.selected()
        if chosen:self.detail.setPlainText(json.dumps(dict(manifest=chosen[0].model_dump(),metrics=[m.model_dump() for m in self.metric_cache.get(chosen[0].run_id,[])]),indent=2))
    def replay(self):
        r=self.single()
        if r.status!='COMPLETED':raise ValueError('Replay requires a completed run')
        self.store.verify(r);self.main.load_replay(str(self.store.resolve(r.files['telemetry'])))
    def reproduce(self):
        self.idle();r=self.single()
        if not self.may_start():              # refused or cancelled: nothing enters the queue
            self.events.appendPlainText('Reproduction not queued');return
        new=self.store.retry(r.run_id,reproduce=True);self.events.appendPlainText('Reproduction queued as '+new.run_id);self.launch()
    def retry(self):
        self.idle();r=self.single();self.store.retry(r.run_id);self.poll()
    def filter_rows(self):
        query=self.filter.text().lower()
        for i in range(self.table.rowCount()):self.table.setRowHidden(i,query not in ' '.join(self.table.item(i,j).text().lower() for j in range(self.table.columnCount())))
    def poll(self):
        busy=bool(self.main.busy_reason())
        for name in ('New experiment','Open','Clone','Start / resume missing'):
            self.buttons[name].setEnabled(not busy and self.main.replay is None)
        self.buttons['Pause queue'].setEnabled(self.active and not self.runner.paused.is_set())
        self.buttons['Resume queue'].setEnabled(self.active and self.runner.paused.is_set())
        for name in ('Cancel pending','Cancel active + pending'):self.buttons[name].setEnabled(self.active)
        if getattr(self,'export_error',None):
            error=self.export_error;self.export_error=None
            self.main.report_error('Experiment export failed',error)
        if getattr(self,'export_result',None):
            self.events.appendPlainText(self.export_result);self.export_result=None
        if not self.store:return
        try:
            if self.runner.error and self.runner.error!=getattr(self,'_reported_runner_error',None):
                self._reported_runner_error=self.runner.error
                self.main.report_error('Experiment stopped after an error',RuntimeError(self.runner.error),
                    'Completed runs remain unchanged. Reopen the experiment and use explicit Retry for failed/interrupted runs.')
            records=self.store.records();signature=tuple((r.run_id,r.status) for r in records)
            counts={s:sum(r.status==s for r in records) for s in ('QUEUED','PREPARING','RUNNING','COMPLETED','FAILED','CANCELLED','INTERRUPTED')}
            self.progress.setText(self.store.experiment.name+'  |  '+'  '.join(f'{k}: {v}' for k,v in counts.items())+('  |  QUEUE PAUSED' if self.runner.paused.is_set() else ''))
            if signature==self.signature:return
            seen=getattr(self,'_reported_failed_runs',set())
            failures=[r for r in records if r.status=='FAILED' and r.run_id not in seen]
            if failures:
                self._reported_failed_runs=seen|{r.run_id for r in failures}
                self.main.report_error('Experiment run failed',RuntimeError('\n'.join(r.error or 'Run failed' for r in failures)),
                    'Other records are retained. Inspect Run detail / Open Log, correct the cause, then select Retry failed/cancelled.')
            self.signature=signature;selected={r.run_id for r in self.selected()};self.records=records;self.metric_cache=self.store.metrics(self.metric_cache)
            swept=swept_columns(records);base_headers=['Run','Hs\n[m]','Tp\n[s]','Heading\n[deg]','Seed','Status','Pointing RMS\n[deg]','AZ current RMS\n[A]','Config hash']
            self.table.setSortingEnabled(False);self.table.setColumnCount(len(base_headers)+len(swept));self.table.setHorizontalHeaderLabels(base_headers+[f'{path}\n[{unit}]' for path,unit in swept]);self.table.setRowCount(len(records))
            for i,r in enumerate(records):
                ms={m.metric_id:m.value for m in self.metric_cache.get(r.run_id,[])}
                values=[r.label,r.scenario.hs_m,r.scenario.tp_s,float(np.rad2deg(r.scenario.heading_rad)),r.seed,r.status,
                    ms.get('pointing_error_deg__rms'),ms.get('az_motor_current_A__rms'),r.configuration_hash]+[swept_value(r,path) for path,_ in swept]
                for j,value in enumerate(values):
                    item=NumberItem(value) if isinstance(value,(int,float)) else QTableWidgetItem('N/A' if value is None else str(value))
                    if j==0:item.setData(Qt.ItemDataRole.UserRole,r.run_id);item.setToolTip(r.run_id)
                    if j==8:item.setToolTip(r.configuration_hash)
                    if j>8 and value is None:item=QTableWidgetItem('not set')
                    self.table.setItem(i,j,item)
                if r.run_id in selected:self.table.selectRow(i)
                if r.status=='COMPLETED' and r.source_run_id:
                    source=self.store.get(r.source_run_id)
                    if source.status=='COMPLETED':self.events.appendPlainText(json.dumps(compare_reproduction(self.store,source.run_id,r.run_id)))
            self.table.setSortingEnabled(True);self.filter_rows()
            for box in (self.baseline,self.candidate):
                previous=box.currentData();box.clear();varying=varying_overrides(records)
                for r in records:
                    told=''.join(f' · {key} {r.overrides[key]:g}' for key in varying if key in r.overrides)
                    if box.findData(r.configuration_hash)<0:box.addItem(f'Hs {r.scenario.hs_m:g} / Tp {r.scenario.tp_s:g} / {r.configuration_hash[:8]}{told}',r.configuration_hash);box.setItemData(box.count()-1,'Configuration '+r.configuration_hash,Qt.ItemDataRole.ToolTipRole)
                index=box.findData(previous)
                if index>=0:box.setCurrentIndex(index)
            if self.candidate.count()>1 and self.candidate.currentIndex()==self.baseline.currentIndex():self.candidate.setCurrentIndex(1)
            stats=aggregate(records,self.metric_cache);self.ensemble_table.setSortingEnabled(False);self.ensemble_table.setRowCount(len(stats))
            for i,a in enumerate(stats):
                values=[a['configuration_hash'],a['metric_id']+' ['+str(a['unit'])+']',a['n'],a['failed_n'],a['mean'],a['std'],a['ci95_low'],a['ci95_high'],', '.join(a['contributing_run_ids'])]
                for j,value in enumerate(values):
                    item=NumberItem(value) if isinstance(value,(int,float)) else QTableWidgetItem('N/A' if value is None else str(value))
                    item.setToolTip(str(value));self.ensemble_table.setItem(i,j,item)
            self.ensemble_table.setSortingEnabled(True)
        except Exception as exc:
            key=str(exc)
            if key!=getattr(self,'_reported_read_error',None):
                self._reported_read_error=key
                self.main.report_error('Experiment records could not be read',exc)
    def ran_value(self,r,path):
        """The value the solver bound, from the metadata.json of that run; None when the run has none."""
        cache=self.__dict__.setdefault('_ran_configuration',{})
        if r.run_id not in cache:
            try:cache[r.run_id]=json.loads(self.store.resolve(r.files['metadata']).read_text(encoding='utf-8')).get('configuration') or {}
            except (KeyError,OSError,ValueError):cache[r.run_id]={}
        value=cache[r.run_id]
        for step in RAN_FIELDS.get(path,('',)):
            try:value=value[step]
            except (KeyError,IndexError,TypeError):return None
        return value if isinstance(value,(int,float)) and not isinstance(value,bool) else None
    def parameter(self,r,path):
        """What this run ran with: the scenario of its record, else its metadata, else its recorded override. None = NOT RECORDED: no constant stands in for it."""
        if path.startswith('scenario.'):return getattr(r.scenario,path.split('.',1)[1])
        ran=self.ran_value(r,path)
        return ran if ran is not None else r.overrides.get(path)
    def draw(self):
        if not self.store:return
        metric=self.metric_selector.currentData();xkey=self.x.currentText();kind=self.kind.currentText();groups={};unknown=0
        for r in self.records:
            if r.status!='COMPLETED' or r.source_run_id:continue
            m=next((m for m in self.metric_cache.get(r.run_id,[]) if m.metric_id==metric and m.status=='OK'),None)
            if m and self.parameter(r,xkey) is None:unknown+=1
            elif m:groups.setdefault(r.configuration_hash,[]).append((self.parameter(r,xkey),m.value,r,m.unit))
        if kind=='Line' and len({g[0][0] for g in groups.values()})!=len(groups):          # before anything is drawn: a refused plot leaves the one on screen, and its note, whole
            raise ValueError('Line plot requires X to uniquely identify configurations; use scatter or response map')
        missing=f' · X {NOT_RECORDED} for {unknown} run(s): left out' if unknown else ''
        self.plot.clear();self.plot.setLabel('bottom',xkey,units=PARAMETERS[xkey].unit)
        if not groups:
            self.plot_note.setText(f'{xkey}: {NOT_RECORDED}, nothing to plot' if unknown else '');return
        self.plot.setLabel('left',metric,units=next(iter(groups.values()))[0][3]);colors=['#65c4d4','#e7b66c','#aa9ee5','#8bb99b']
        if kind=='Response map':
            points=[];averages=[np.mean([v[1] for v in g]) for g in groups.values()];lo=min(averages);hi=max(averages)
            for group,mean in zip(groups.values(),averages):
                x=group[0][0];y=self.parameter(group[0][2],self.y.currentText());fraction=(mean-lo)/(hi-lo) if hi>lo else .5
                # Sequential blue → amber scale, never a cyclic hue wheel that
                # would give the lowest and highest values the same color.
                color=(int(50+185*fraction),int(110+85*fraction),int(190-105*fraction))
                points.append(dict(pos=(x,y),brush=pg.mkBrush(*color),size=18,data=dict(mean=float(mean),run_ids=[v[2].run_id for v in group])))
            self.plot.addItem(pg.ScatterPlotItem(spots=points,hoverable=True,tip=lambda x,y,data:f'X={x:g}, Y={y:g}\nMean={data["mean"]:.8g}\nRun IDs: '+', '.join(data['run_ids'])));self.plot.setLabel('left',self.y.currentText(),units=PARAMETERS[self.y.currentText()].unit)
            self.plot_note.setText(f'Response map: {metric} · blue (low) {lo:.6g} → amber (high) {hi:.6g}. Hover for value/run IDs. No interpolation.'+missing)
            return
        for i,group in enumerate(groups.values()):
            x=np.array([v[0] for v in group]);y=np.array([v[1] for v in group]);color=colors[i%len(colors)]
            if kind=='Scatter':self.plot.plot(x,y,pen=None,symbol='o',symbolBrush=color)
            elif kind=='Line':self.plot.plot(x,y,pen=None,symbol='o',symbolBrush=color)
            elif kind=='Error bars':
                stats=next(a for a in aggregate(self.records,self.metric_cache) if a['configuration_hash']==group[0][2].configuration_hash and a['metric_id']==metric)
                mean=float(y.mean());self.plot.plot([x[0]],[mean],pen=None,symbol='o',symbolBrush=color)
                if stats['ci95_low'] is not None:self.plot.addItem(pg.ErrorBarItem(x=np.array([x[0]]),y=np.array([mean]),height=np.array([stats['ci95_high']-stats['ci95_low']]),beam=.02,pen=color))
            else:
                q=np.percentile(y,[0,25,50,75,100]);width=max(abs(x[0])*.015,.015)
                self.plot.addItem(pg.ErrorBarItem(x=np.array([x[0]]),y=np.array([(q[0]+q[4])/2]),height=np.array([q[4]-q[0]]),beam=width,pen=color))
                self.plot.addItem(pg.BarGraphItem(x=[x[0]],y0=[q[1]],height=[q[3]-q[1]],width=width,brush=pg.mkBrush(color),pen=color))
                self.plot.plot([x[0]-width/2,x[0]+width/2],[q[2],q[2]],pen='#ffffff')
        if kind=='Line':
            # Only connect configurations when X uniquely identifies each one.
            means=sorted((g[0][0],float(np.mean([v[1] for v in g]))) for g in groups.values())
            self.plot.plot([v[0] for v in means],[v[1] for v in means],pen=colors[0])
        self.plot_note.setText('Unique wave seeds; error bars = Student t 95% mean CI (none for n=1). Box = quartiles, median, min/max. Raw units retained.'+missing)
    def comparison(self):
        if not self.store:return
        self.comparison_text.clear()              # first: a failure below must not leave another comparison on screen under these selections
        definition=ComparisonDefinition(baseline_hash=self.baseline.currentData(),candidate_hash=self.candidate.currentData(),metric_id=self.metric_selector.currentData())
        try:result=compare([r for r in self.records if not r.source_run_id],self.metric_cache,definition)
        except ValueError as exc:
            if 'No common seeds' not in str(exc):raise
            text=('No common seeds between these two configurations, so no paired comparison: a paired difference needs the same wave seeds on both sides. '
                  'Clone this experiment, tick "Paired / common random numbers" on tab 5 Seeds, and run the clone.')
            self.comparison_text.setPlainText('NO COMPARISON\n'+text);self.tabs.setCurrentIndex(3)
            raise ValueError(text) from exc
        from marine_sat_sim.components.bench import configuration_differences, difference_text
        left=next((r for r in self.records if r.configuration_hash==definition.baseline_hash),None)
        right=next((r for r in self.records if r.configuration_hash==definition.candidate_hash),None)
        differences=configuration_differences(left.project,right.project) if left and right else None
        heading=difference_text(differences) if differences is not None else 'Configuration snapshots unavailable'
        told=configuration_differences_text(left,right) if left and right else ''
        self.comparison_text.setPlainText(heading+('\n'+told if told else '')+'\n\n'+json.dumps(result,indent=2));self.tabs.setCurrentIndex(3)
    def overlay(self):
        selected=self.selected()
        if not 1<=len(selected)<=4:raise ValueError('Select between one and four completed runs')
        key=self.channel.text().strip();runs=[]
        for r in selected:                    # all or nothing: a run that cannot be drawn leaves the plot as it was
            if r.status!='COMPLETED':raise ValueError('Only completed runs can be overlaid')
            rows=self.store.rows(r)
            if key not in rows[0]:raise ValueError('Incompatible/missing channel: '+key)
            runs.append((r,rows))
        self.time_plot.clear()
        for i,(r,rows) in enumerate(runs):
            # Decimation here affects visualization only; raw is unchanged.
            subset=rows[::max(1,len(rows)//3000)]
            self.time_plot.plot([v['time_s'] for v in subset],[v[key] for v in subset],pen=['#65c4d4','#e7b66c','#aa9ee5','#8bb99b'][i],name=f'{r.label} seed {r.seed}')
        self.time_plot.setLabel('bottom','Time',units='s');self.time_plot.setLabel('left',key,units=unit_for(key));self.tabs.setCurrentIndex(4)
    def export(self):
        self.idle()
        if not self.store:raise ValueError('No experiment')
        if self.export_thread and self.export_thread.is_alive():raise ValueError('Export already active')
        path=QFileDialog.getExistingDirectory(self,'Choose export parent directory',str(self.store.folder))
        if not path:return
        from marine_sat_sim.experiments.models import uid
        destination=Path(path)/('export-'+uid());store=self.store
        def job():
            try:export_experiment(store,destination)
            except Exception as exc:self.export_error=exc;self.export_result='Export failed. Completed records remain unchanged; see Open Log.'
            else:self.export_result='Export complete: '+str(destination)
        self.export_result=None;self.export_thread=threading.Thread(target=job,daemon=False);self.export_thread.start()
        self.events.appendPlainText('CSV + MAT export running in background: '+str(destination))
