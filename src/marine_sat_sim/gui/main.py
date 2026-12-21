"""Native desktop shell. Widgets call the application API, never solve dynamics."""
import argparse
import json
import math
import sys
import time
from pathlib import Path
from marine_sat_sim.locations import workspace_root
from PySide6.QtCore import Qt,QTimer,QAbstractTableModel,QModelIndex,QUrl,Signal
from PySide6.QtGui import QAction,QColor,QShortcut,QKeySequence,QDesktopServices
from PySide6.QtWidgets import (QApplication,QMainWindow,QDockWidget,QWidget,QVBoxLayout,QHBoxLayout,QLabel,
    QPushButton,QTabWidget,QTreeWidget,QTreeWidgetItem,QFormLayout,QLineEdit,QScrollArea,QPlainTextEdit,
    QComboBox,QFileDialog,QMessageBox,QTableView,QSlider,QInputDialog,QCheckBox,QSizePolicy,QToolButton,QMenu,QToolBar,QHeaderView,QDoubleSpinBox,QFrame)
import numpy as np
import pyqtgraph as pg
import pyqtgraph.exporters
from marine_sat_sim.application.project import new_project,load_project,save_project,REGISTRY
from marine_sat_sim.application.service import SimulationController,unit_for,group_for,export_csv,export_mat,validation_evidence,STATUS
from marine_sat_sim.application.replay import Replay
from . import run_gate
from .export_files import NotPlaced,held_run,place
from .numbers import parse_decimal,DecimalSpinBox,announce
from .model_builder import ModelBuilder
from .viewport import Viewport
from .icons import icon
from marine_sat_sim.application.presentation import (property_label,PROPERTY_HELP,display_unit,to_display,from_display,signal_label,display_settings,DISPLAY_DEFAULTS)

ROOT=workspace_root()
OUTPUT=ROOT/'outputs/milestone_0_5_1/interactive'
OPEN_PROJECT_FILTER='MarineSat project (*.msatproj *.json);;All files (*)'     # a saved project may carry either extension (e.g. design_project.json)
from .theme import THEME,COLORS,VERSION
from .workstation import FlowLayout
SUBTITLE='Marine Satellite Antenna Engineering Simulator · SIMULATION-BASED (synthetic fixtures; NOT a physically validated digital twin)'
PLOT_CAPTION='Display decimation ≤1800 samples per curve; raw CSV/MAT export keeps full solver resolution.'


class DataModel(QAbstractTableModel):
    def __init__(self): super().__init__(); self.rows=[]; self.columns=[]
    def set_rows(self,rows,columns=None):
        self.beginResetModel(); self.rows=rows
        self.columns=columns or (list(rows[0])[:12] if rows else []); self.endResetModel()
    def rowCount(self,parent=QModelIndex()): return 0 if parent.isValid() else len(self.rows)
    def columnCount(self,parent=QModelIndex()): return len(self.columns)
    def data(self,index,role=Qt.ItemDataRole.DisplayRole):
        if role==Qt.ItemDataRole.TextAlignmentRole:return Qt.AlignmentFlag.AlignRight|Qt.AlignmentFlag.AlignVCenter
        if role==Qt.ItemDataRole.DisplayRole and index.isValid():
            value=self.rows[index.row()].get(self.columns[index.column()])
            return str(value) if isinstance(value,bool) else f'{value:.7g}' if value is not None else '—'
    def headerData(self,section,orientation,role=Qt.ItemDataRole.DisplayRole):
        if role==Qt.ItemDataRole.ToolTipRole and orientation==Qt.Orientation.Horizontal:return self.columns[section]+' — raw SI channel'
        if role==Qt.ItemDataRole.DisplayRole:
            return f'{signal_label(self.columns[section])}\n[{unit_for(self.columns[section])}]' if orientation==Qt.Orientation.Horizontal else str(section)


PLOTS=[('Vessel attitude','deg',['vessel_roll_rad','vessel_pitch_rad','vessel_yaw_rad']),
    ('Heave (NED, +down)','m',['vessel_heave_m']),('AZ tracking','deg',['target_azimuth_rad','antenna_azimuth_rad']),
    ('EL tracking','deg',['target_elevation_rad','antenna_elevation_rad']),('AZ current','A',['az_motor_current_A']),
    ('EL current','A',['el_motor_current_A']),('Motor torque','N·m',['az_motor_torque_Nm','el_motor_torque_Nm']),
    ('Pointing error','deg',['pointing_error_deg'])]


class Analysis(QWidget):
    def __init__(self):
        super().__init__(); layout=QVBoxLayout(self); bar=QHBoxLayout(); layout.addLayout(bar)
        self.paused=QCheckBox('Pause display'); bar.addWidget(self.paused)
        auto=QPushButton('Autoscale'); clear=QPushButton('Clear display'); export=QPushButton('Export plot image')
        for b in [auto,clear,export]: bar.addWidget(b)
        self.canvas=pg.GraphicsLayoutWidget(); self.canvas.setBackground('#101c29'); layout.addWidget(self.canvas)
        self.plots=[]; self.curves=[]; self.clear_time=-1.; self.last_time=0.
        self.readout=QLabel('Hover a plot for engineering values');bar.addWidget(self.readout,1)
        self.metrics=QLabel('');layout.addWidget(self.metrics)
        self.caption=QLabel(PLOT_CAPTION);self.caption.setObjectName('plotCaption');self.caption.setStyleSheet('color:#93aabc;font-size:11px;');layout.addWidget(self.caption)
        self.crosshairs=[];self.hover_proxies=[]
        for i,(title,unit,keys) in enumerate(PLOTS):
            plot=self._new_plot(i//2,i%2,title,unit,legend=len(keys)>1)
            for j,key in enumerate(keys):
                target=key.startswith('target_')
                color=COLORS['warning'] if target else COLORS['accent'] if key.startswith('antenna_') else [COLORS['accent'],'#a29cda','#93bda8'][j%3]
                pen=pg.mkPen(color,width=1.6,style=Qt.PenStyle.DashLine if target else Qt.PenStyle.SolidLine)
                self.curves.append((plot.plot(pen=pen,name=signal_label(key)),key))
        auto.clicked.connect(lambda:[p.enableAutoRange() for p in self.plots]); clear.clicked.connect(self.clear)
        export.clicked.connect(self.export_image)
        export.setToolTip(PLOT_CAPTION+' The image shows the displayed (decimated) curves.')
    def _new_plot(self,row,col,title,unit,legend):
        """One plot: fixed SI units (no auto prefix on either axis), legend only when several curves share
        the axes, X axis linked to the first plot so zoom / pan act on all plots together."""
        plot=self.canvas.addPlot(row=row,col=col,title=title); plot.setLabel('left',unit);plot.setLabel('bottom','Time',units='s')
        plot.getAxis('left').enableAutoSIPrefix(False);plot.getAxis('bottom').enableAutoSIPrefix(False)
        if legend:plot.addLegend(offset=(8,8))
        plot.showGrid(x=True,y=True,alpha=.12)
        if self.plots:plot.setXLink(self.plots[0])
        self.plots.append(plot);self.add_crosshair(plot,unit);return plot
    def clear(self):
        self.clear_time=self.last_time
        for curve,key in self.curves: curve.setData([],[])
    def add_signal(self,key):
        unit=display_unit(unit_for(key)) or '—'          # booleans / counters: declared unit-less, never blank
        plot=self._new_plot(len(self.plots)//2,len(self.plots)%2,signal_label(key),unit,legend=False)
        self.curves.append((plot.plot(pen=pg.mkPen('#65c4d4',width=1.5)),key))
    def add_crosshair(self,plot,unit):
        v=pg.InfiniteLine(angle=90,movable=False,pen=pg.mkPen('#829bb2',style=Qt.PenStyle.DotLine))
        h=pg.InfiniteLine(angle=0,movable=False,pen=pg.mkPen('#829bb2',style=Qt.PenStyle.DotLine))
        plot.addItem(v,ignoreBounds=True);plot.addItem(h,ignoreBounds=True);self.crosshairs.append((v,h))
        def hover(event):
            pos=event[0]
            if plot.sceneBoundingRect().contains(pos):
                point=plot.vb.mapSceneToView(pos);v.setPos(point.x());h.setPos(point.y())
                from bisect import bisect_left
                values=[]
                for curve in plot.listDataItems():
                    x,y=curve.getData()
                    if x is not None and len(x):
                        i=min(bisect_left(x,point.x()),len(x)-1)
                        if i and abs(x[i-1]-point.x())<abs(x[i]-point.x()):i-=1
                        values.append(f'{curve.opts.get("name") or "signal"}: {y[i]:.4g}')
                self.readout.setText(f't {point.x():.3f} s · '+ ' / '.join(values)+f' {unit}')
        self.hover_proxies.append(pg.SignalProxy(plot.scene().sigMouseMoved,rateLimit=20,slot=hover))
    def present(self,rows):
        if not rows or self.paused.isChecked(): return
        self.last_time=rows[-1]['time_s']; selected=[r for r in rows if r['time_s']>self.clear_time]
        # Same displayed values as to_display(r.get(key,nan),unit_for(key)) per point, computed once per curve:
        # the time axis is built once, unit_for once per key, and the rad->deg conversion is vectorised
        # (value*180/pi, the same IEEE operations in the same order). Display only; exports read the bus.
        times=np.fromiter((r['time_s'] for r in selected),dtype=float,count=len(selected))
        nan=float('nan')
        for curve,key in self.curves:
            unit=unit_for(key);values=[r.get(key,nan) for r in selected]
            if unit in ('rad','rad/s'):
                try:values=np.asarray(values,dtype=float)*180/math.pi
                except (TypeError,ValueError):values=[to_display(v,unit) for v in values]   # e.g. None samples: unchanged path
            curve.setData(times,values)
        if selected and 'pointing_error_deg' in selected[0]:
            from marine_sat_sim.engineering.report import pointing_metrics
            values=pointing_metrics(selected)
            self.metrics.setText(
                f'RMS pointing {values["rms_pointing_error_deg"]:.3f} deg    '
                f'max |error| {values["max_pointing_error_deg"]:.3f} deg    '
                f'mean {values["mean_pointing_error_deg"]:.3f} deg    '
                f'{values["samples"]} samples')
    def export_image(self):
        path,_=QFileDialog.getSaveFileName(self,'Export analysis image','','PNG (*.png)')
        if path: pg.exporters.ImageExporter(self.canvas.scene()).export(path)


class MainWindow(QMainWindow):
    _start_result=Signal(object)  # worker thread -> UI thread (queued)
    def __init__(self,output_root=OUTPUT/'runs'):
        from .gpu_select import select_high_performance_adapter
        select_high_performance_adapter()  # before the Qt Quick 3D view creates its D3D device
        super().__init__(); self.project=new_project()
        self._start_result.connect(self._science_started,Qt.ConnectionType.QueuedConnection); self.project_path=None; self.dirty=False;self.locked=False
        from marine_sat_sim.advanced.runner import AdvancedSimulationController   # advanced=None -> parent SimulationController path (byte-identical)
        self.controller=AdvancedSimulationController(output_root);self.replay=None;self.latest_rows=[];self.last_row=None
        self.active_run=run_gate.ActiveRun()       # NONE/CAPTURED/RUNNING/COMPLETED/STOPPED/ERROR/REPLAY + the manifest taken at Run
        self.last_count=-1;self.last_state='';self.last_table=0.;self.event_cursor=0;self.last_wall=time.perf_counter()
        self.tick_intervals=[];self.frame_costs=[];self.signal_keys=[];self.replay_accumulator=0.
        self.setWindowTitle('MarineSat Engineering Simulator'); self.resize(1540,960); self.setMinimumSize(1100,650)
        self.setStyleSheet(THEME);self.actions={}
        self.file_menu=self.menuBar().addMenu('File');self.view_menu=self.menuBar().addMenu('View');self.export_menu=self.menuBar().addMenu('Export')
        self.tabs=QTabWidget();self.setCentralWidget(self.tabs)
        self.welcome=self.make_welcome();self.tabs.addTab(self.welcome,'Welcome')
        self.builder=ModelBuilder(self.project);self.builder.changed.connect(self.mark_dirty)
        self.builder.selected.connect(self.inspect);self.builder.error.connect(lambda m:self.message('ERROR',m))
        model=QWidget();ml=QVBoxLayout(model);hint=QLabel(f'MODEL BUILDER   /   scenario adapter · package v{VERSION}     ·     Space-drag: pan   Wheel: zoom   F: fit   Delete: remove')
        mb=QHBoxLayout();mb.addWidget(hint,1);auto_layout=QPushButton('Auto Layout');auto_layout.clicked.connect(lambda:self.builder.auto_layout());mb.addWidget(auto_layout)
        ml.addLayout(mb);ml.addWidget(self.builder);ml.addWidget(QLabel('○ Input  /  □ Output    ·    Solid: plant/environment/data    ·    Dashed: control/measurement/target    ·    Crossings are not junctions'))
        self.tabs.addTab(model,'Model Builder')
        scene=QWidget();sl=QVBoxLayout(scene);tools=FlowLayout();sl.addLayout(tools)
        self.camera=QComboBox();self.camera.addItems(['FOLLOW','BOW','STERN','ANTENNA','ENGINEERING','FREE','Selected Component']);self.camera.setCurrentText('FOLLOW');tools.addWidget(self.camera)
        self.hud_mode=QComboBox();self.hud_mode.addItems(['MINIMAL','ENGINEERING','FULL','PAPER']);self.hud_mode.setCurrentText('ENGINEERING');tools.addWidget(self.hud_mode)
        self.overlays=QCheckBox('Overlays');self.overlays.setChecked(False);self.overlays.setToolTip('Required LOS, actual boresight, and other engineering vectors. Off in the normal watch view.');tools.addWidget(self.overlays)
        self.sea_label=QLabel('Hs 1.0 m / Tp 7.0 s · GEO 42° E');self.sea_label.setVisible(False)
        self.quality=QComboBox();self.quality.addItems(['LOW','STANDARD','HIGH']);self.quality.setCurrentText('STANDARD');self.quality.setToolTip('STANDARD is the P2200 acceptance preset.');tools.addWidget(self.quality)
        self.draft=DecimalSpinBox();self.draft.setRange(-2.,2.);self.draft.setSingleStep(.05);self.draft.setDecimals(2);self.draft.setSuffix(' m vis. draft');self.draft.setToolTip('Visual waterline offset only. Does not change hydrodynamics.');tools.addWidget(self.draft)
        options=QToolButton();options.setText('Display');options.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.display_menu=QMenu(options);options.setMenu(self.display_menu);tools.addWidget(options)
        from marine_sat_sim.visualization.unreal_bridge import UnrealStateBridge
        from marine_sat_sim.application.visual_catalog import unreal_vessel_visual_catalog
        self.unreal_bridge=UnrealStateBridge()
        self.unreal_menu=self.view_menu.addMenu('Developer · Unreal (legacy, not required)')
        self.unreal_menu.addAction('Connect to Unreal on localhost',self.connect_unreal)
        self.unreal_menu.addAction('Disconnect',self.unreal_bridge.close)
        for identity,asset in unreal_vessel_visual_catalog().items():
            self.unreal_menu.addAction(identity,lambda checked=False,v=asset.visual_asset_id:self.select_unreal_visual(v))
        from marine_sat_sim.application.antenna_visual_selection import catalog
        antenna_menu=self.view_menu.addMenu('Unreal antenna · VISUAL_ONLY')
        for identity,label in catalog().items():
            antenna_menu.addAction(label,lambda checked=False,v=identity:self.select_unreal_antenna(v))
        antenna_menu.addSeparator()
        antenna_menu.addAction('Engineering mode · exposed',lambda:self.set_unreal_radome(False))
        antenna_menu.addAction('Marine radome · opaque',lambda:self.set_unreal_radome(True))
        self.display_actions={}
        for key,label in [('show_hud','HUD / scientific badge'),('shadows','Shadows'),('foam','Visual foam (not wave-breaking CFD)'),('world_axes','World axes'),('body_axes','Vessel body axes'),('pedestal_axes','Pedestal axes'),('boresight_visible','Actual boresight — solid'),('target_visible','Required LOS — dashed'),('satellite_marker','Satellite visual marker (not orbit scale)'),('radome_visible','Radome view (off = engineering gimbal)'),('wave_direction','Wave propagation arrow'),('wind_direction','Wind arrow (if recorded)'),('mount_visible','Mount reference'),('wind_instrument','Wind instrument (anemometer + vane, TRUE WIND)'),('airflow_visible','Air flow visualization (TRUE WIND vectors)')]:
            action=self.display_menu.addAction(label);action.setCheckable(True);action.setChecked(DISPLAY_DEFAULTS[key]);action.toggled.connect(lambda value,k=key:self.change_display(k,value));self.display_actions[key]=action
        full=QPushButton('Full screen');full.clicked.connect(self.fullscreen_scene);tools.addWidget(full)
        capture=QPushButton('Capture');capture.clicked.connect(self.capture_scene);tools.addWidget(capture);tools.addStretch()
        self.scene_page=scene;self.scene_tools=tools;self.scene_fullscreen=full;self.scene_capture=capture   # responsive.py (low-resolution policy)
        fit=QPushButton('Fit');fit.clicked.connect(self.viewport_fit);tools.insertWidget(1,fit)
        fit.setText('Fit vessel');fit.setToolTip('Reset orbit/pan/zoom and frame the representative vessel')
        antenna=QPushButton('Fit antenna');antenna.clicked.connect(lambda:self.camera.setCurrentText('ANTENNA'));tools.insertWidget(2,antenna)
        focus=QPushButton('Focus selected');focus.clicked.connect(lambda:self.components_workspace.locate());tools.insertWidget(3,focus)
        labels=QCheckBox('Labels');labels.toggled.connect(lambda value:self.viewport.set_option('component_labels',value));tools.insertWidget(2,labels);self.scene_labels=labels
        demo_menu=self.view_menu.addMenu('Synthetic sea replays')
        for case,desc in [('light','Light · Hs 0.3 m / Tp 5 s'),('moderate','Moderate · Hs 1 m / Tp 7 s'),('rougher','Rougher · Hs 2 m / Tp 9 s')]:
            demo_menu.addAction(desc,lambda checked=False,c=case:self.open_visual_demo(c))
        self.viewport=Viewport();self.viewport.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Expanding)
        self.unreal_target_label=QLabel('REPRESENTATIVE GEOMETRY · NOT MATCHED   |   Drag: orbit · Right drag: pan · Wheel: zoom')
        self.unreal_target_label.setWordWrap(True);sl.addWidget(self.unreal_target_label)
        sl.addWidget(self.viewport,1);self.tabs.addTab(scene,'3D Simulator')
        self.camera.currentTextChanged.connect(self.change_camera);self.hud_mode.currentTextChanged.connect(self.change_hud_mode);self.overlays.toggled.connect(self.change_overlays)
        self.quality.currentTextChanged.connect(lambda value:self.change_display('quality','MEDIUM' if value=='STANDARD' else value))
        self.draft.valueChanged.connect(lambda value:self.change_display('visual_draft_offset_m',float(value)));announce(self,self.draft,'Visual draft')
        self.analysis=Analysis();self.tabs.addTab(self.analysis,'Plots')
        self.data_model=DataModel();self.data_table=QTableView();self.data_table.setModel(self.data_model);self.data_table.setAlternatingRowColors(True)
        self.data_table.horizontalHeader().setMinimumSectionSize(110);self.data_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        data=QWidget();dl=QVBoxLayout(data);self.channel_combo=QComboBox();add=QPushButton('Add data column');add.clicked.connect(self.add_column)
        db=QHBoxLayout();db.addWidget(QLabel('Full-resolution raw data'));db.addWidget(self.channel_combo);db.addWidget(add);dl.addLayout(db);dl.addWidget(self.data_table)
        self.tabs.addTab(data,'Data')
        self.validation=QPlainTextEdit();self.validation.setReadOnly(True);self.tabs.addTab(self.validation,'Validation')
        from .experiments import ExperimentsWidget
        self.experiments=ExperimentsWidget(self,ROOT/'outputs/experiments')
        self.tabs.addTab(self.experiments,'Experiments')
        self.make_docks();self.make_actions();self.refresh_validation()
        from .components import ComponentsWorkspace
        self.component_replay_project=None
        self.components_workspace=ComponentsWorkspace(self)
        self.tabs.addTab(self.components_workspace,'Component Catalog')
        from .integrated_catalog import IntegratedCatalog
        self.integrated_catalog=IntegratedCatalog(self.components_workspace)
        self.catalog_dock=self.dock('Component Catalog / Comparison',self.integrated_catalog,Qt.DockWidgetArea.BottomDockWidgetArea)
        self.catalog_dock.setObjectName('integratedCatalogDock');self.catalog_dock.setMinimumHeight(200)
        # Resizable engineering workspace: the central tab stack must not inherit the largest page minimum
        # (the Start / Components pages asked for 650-690 px, which pinned the bottom panels at their minimum).
        self.tabs.setMinimumSize(420,360)   # protects the 3D workspace height against tall bottom/side panels
        self.setCorner(Qt.Corner.BottomLeftCorner,Qt.DockWidgetArea.BottomDockWidgetArea)
        self.setCorner(Qt.Corner.BottomRightCorner,Qt.DockWidgetArea.BottomDockWidgetArea)
        self.viewport.install_components(self.project)
        self.viewport.component_selected.connect(self.select_component)
        self.viewport.slot_selected.connect(self.select_installation_slot)
        self.builder.selected.connect(lambda c:self.viewport.select_component(c.id))
        self.assembly_tree=QTreeWidget();self.assembly_tree.setHeaderHidden(True)
        self.left_tabs.addTab(self.assembly_tree,'Assembly')
        self.assembly_tree.itemClicked.connect(lambda item,col:self.select_component(item.data(0,Qt.ItemDataRole.UserRole)))
        self.refresh_assembly_tree()
        components_menu=self.menuBar().addMenu('Components')
        components_menu.addAction('MODULAR VIRTUAL TEST BENCH',self.show_component_layout)
        components_menu.addAction('Catalog',lambda:self.tabs.setCurrentWidget(self.components_workspace))
        from .parametric import open_parametric
        components_menu.addAction('Component Library / Assembly & parametric configuration…',lambda:self.safe(lambda:open_parametric(self)))
        components_menu.addAction('Open Install / Change panel',lambda:self.show_bottom_panel(self.catalog_dock))
        components_menu.addAction('Drive design panel',lambda:self.show_bottom_panel(self.drive_dock))
        self.cancel_drive_action=components_menu.addAction('Cancel DRIVE DESIGN comparison',lambda:self.safe(self.cancel_drive_comparison))
        self.cancel_drive_action.setToolTip('Stop the BASELINE vs CANDIDATE comparison; it leaves no result.')
        components_menu.aboutToShow.connect(lambda:self._enable(self.cancel_drive_action,self.drive_design_busy(),'no DRIVE DESIGN comparison is running'))
        self.fullscreen_snapshot=None;self.escape_scene=QShortcut(QKeySequence('Escape'),self)
        self.escape_scene.activated.connect(self.restore_scene);self.escape_scene.setEnabled(False)
        self.slider=QSlider(Qt.Orientation.Horizontal);self.slider.setRange(0,10000);self.slider.sliderMoved.connect(self.seek_replay)
        self.set_slider_enabled(False)
        replaydock=QDockWidget('REPLAY TIMELINE — exact saved samples',self);replaydock.setWidget(self.slider);self.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea,replaydock)
        self.statusBar().showMessage('READY · dt 0.002 s · '+STATUS)
        self.timer=QTimer(self);self.timer.setTimerType(Qt.TimerType.PreciseTimer);self.timer.setInterval(33);self.timer.timeout.connect(self._tick_safely);self.timer.start()
        self.tabs.currentChanged.connect(lambda index:setattr(self,'last_count',-1))
        page=QWidget();layout=QVBoxLayout(page);layout.setContentsMargins(12,12,12,12)
        notice=QLabel('Statuses: EXECUTABLE, REFERENCE_ONLY, SYNTHETIC, PUBLISHED_MODEL, SOURCE_REPRODUCTION, VALIDATED_MODEL, UNKNOWN, BLOCKED, INCOMPATIBLE. REFERENCE_ONLY assets cannot become executable physics. S175 remains PATH C.')
        notice.setWordWrap(True);notice.setObjectName('scientificNote');layout.addWidget(notice)
        self.composition_form=QFormLayout();layout.addLayout(self.composition_form)
        self.scientific_selectors={}
        from marine_sat_sim.application.modular import ROLE_LABELS,REFERENCE_ONLY_OPTIONS,reference_registry
        try:registry=reference_registry()
        except Exception:registry=None
        for kind,label in ROLE_LABELS.items():
            combo=QComboBox();combo.setObjectName('composition_'+kind)
            combo.addItem('UNSELECTED / UNKNOWN','')
            if registry is not None:
                for definition in registry.definitions():
                    if definition.kind==kind:
                        combo.addItem(definition.asset_id+' @ '+definition.version+' ['+definition.provenance.classification+']',
                                      definition.asset_id+'@'+definition.version)
            if kind in REFERENCE_ONLY_OPTIONS:
                combo.addItem(REFERENCE_ONLY_OPTIONS[kind],'REFERENCE_ONLY:'+kind)
            combo.currentIndexChanged.connect(lambda _i,k=kind:self.apply_scientific_role(k))
            self.composition_form.addRow(label,combo);self.scientific_selectors[kind]=combo
        self.scientific_composition=QPlainTextEdit();self.scientific_composition.setReadOnly(True)
        layout.addWidget(self.scientific_composition,1)
        self.scientific_page=page
        self.tabs.addTab(self.scientific_page,'Scientific Composition')
        self.refresh_scientific_composition()
        from .workstation import configure
        configure(self)
        from .installation import configure as configure_installation
        configure_installation(self)
        from .audio_manager import EngineeringAudioManager
        self.audio=EngineeringAudioManager(self);self.audio.apply_settings(self.project.display)
        from .motion_ux import configure as configure_motion
        configure_motion(self)
        from .responsive import configure as configure_responsive
        configure_responsive(self)              # low-resolution 3D-workspace layout policy (presentation only)
        run_gate.configure(self)                # ACTIVE CONFIGURATION strip (takes over the page's info row)
        QTimer.singleShot(100,self.builder.fit)
        QTimer.singleShot(120,self.initialize_engineering_layout)
        self.view_menu.addAction('Retry 3D initialization',lambda:self.safe(self.retry_renderer))
        QTimer.singleShot(200,self.check_renderer)

    def initialize_engineering_layout(self):
        # Deferred layout must never overwrite a replay, live run or user edit
        # started before the first native-window event-loop pass.
        if self.replay is not None or self.locked or self.dirty or self.controller.state in self.controller.ACTIVE:return
        self.left_tabs.setCurrentWidget(self.assembly_tree);self.tabs.setCurrentIndex(2)
        self.select_component('az_motor');self.viewport.ready_preview(self.project)
        for dock in self.findChildren(QDockWidget):
            if dock.windowTitle() in ('SIGNAL BROWSER','MESSAGES / EVENTS','REPLAY TIMELINE — exact saved samples'):dock.hide()
        from .workstation import restore_layout
        restore_layout(self)
        self.dirty=False

    def make_welcome(self):
        page=QWidget();layout=QVBoxLayout(page);layout.setContentsMargins(65,50,65,50);layout.addStretch()
        edition=QLabel(f'ENGINEERING WORKSPACE  /  package v{VERSION}');edition.setObjectName('eyebrow');layout.addWidget(edition)
        title=QLabel('MarineSat\nEngineering Simulator');title.setObjectName('hero');layout.addWidget(title)
        subtitle=QLabel(SUBTITLE);subtitle.setWordWrap(True);subtitle.setStyleSheet('font-size:16px;color:#92b0c5;');layout.addWidget(subtitle)
        layout.addSpacing(25)
        for text,callback in [('New Project',self.new),('Open Project…',self.open_dialog),('Open Example · Hydrodynamic GEO Antenna',self.open_example),('Replay Results…',self.replay_dialog)]:
            button=QPushButton(text);button.setMinimumHeight(42);button.setMaximumWidth(470);button.clicked.connect(callback);layout.addWidget(button)
        layout.addSpacing(24)
        workflow=QLabel('1. Open a project.  2. Validate.  3. Press Run.  4. Watch the Qt 3D view.\nPause, Resume, and Stop stay in MarineSat. Unreal is not part of this path.\n\n6-DOF vessel motion · Actual AZ/EL · Visual sea is not the hydrodynamic model · NOT MATCHED')
        workflow.setObjectName('welcomeCard');workflow.setWordWrap(True);layout.addWidget(workflow)
        layout.addSpacing(16);label=QLabel('SYNTHETIC / SOFTWARE VERIFIED  ·  PHYSICAL VALIDATION PENDING')
        label.setObjectName('scientificNote');layout.addWidget(label);layout.addStretch();return page

    def dock(self,title,widget,area):
        dock=QDockWidget(title,self);dock.setWidget(widget);self.addDockWidget(area,dock);self.view_menu.addAction(dock.toggleViewAction())
        # Controlled docking: panels close / re-open and move between the side or bottom areas, never float.
        dock.setFeatures(QDockWidget.DockWidgetFeature.DockWidgetClosable|QDockWidget.DockWidgetFeature.DockWidgetMovable)
        dock.setAllowedAreas(Qt.DockWidgetArea.LeftDockWidgetArea|Qt.DockWidgetArea.RightDockWidgetArea if area in (Qt.DockWidgetArea.LeftDockWidgetArea,Qt.DockWidgetArea.RightDockWidgetArea)
                             else Qt.DockWidgetArea.BottomDockWidgetArea|Qt.DockWidgetArea.TopDockWidgetArea)
        return dock
    def make_docks(self):
        self.library=QTreeWidget();self.library.setHeaderHidden(True);categories={}
        for key,c in REGISTRY.items():
            if c.category not in categories: categories[c.category]=QTreeWidgetItem(self.library,[c.category.upper()])
            item=QTreeWidgetItem(categories[c.category],[c.name+(' · unavailable' if not c.available else '')]);item.setData(0,Qt.ItemDataRole.UserRole,key)
            item.setIcon(0,icon(c.category,key))
            if not c.available:item.setForeground(0,QColor('#647d90'))
        self.library.expandAll();self.library.itemDoubleClicked.connect(lambda item,col:self.builder.add_component(item.data(0,Qt.ItemDataRole.UserRole)) if item.data(0,Qt.ItemDataRole.UserRole) else None)
        self.left_tabs=QTabWidget();self.left_tabs.addTab(self.library,'Library')
        self.explorer=QTreeWidget();self.explorer.setHeaderHidden(True);self.left_tabs.addTab(self.explorer,'Project');self.refresh_explorer()
        self.explorer.itemClicked.connect(lambda i,c:self.inspect(next(x for x in self.project.graph.components if x.id==i.data(0,Qt.ItemDataRole.UserRole))))
        self.left_tabs.setMinimumWidth(150)
        self.tree_dock=self.dock('Model Builder / Assembly',self.left_tabs,Qt.DockWidgetArea.LeftDockWidgetArea)
        self.inspector=QScrollArea();self.inspector.setWidgetResizable(True);self.inspector.setMinimumWidth(200)
        self.inspector_dock=self.dock('Component Inspector',self.inspector,Qt.DockWidgetArea.RightDockWidgetArea)
        self.console=QPlainTextEdit();self.console.setReadOnly(True);self.console.setMaximumBlockCount(250);self.console.setMaximumHeight(100)
        self.dock('MESSAGES / EVENTS',self.console,Qt.DockWidgetArea.BottomDockWidgetArea)
        self.signals=QTreeWidget();self.signals.setHeaderLabel('Double-click signal to plot');self.signals.itemDoubleClicked.connect(self.add_signal)
        self.dock('SIGNAL BROWSER',self.signals,Qt.DockWidgetArea.RightDockWidgetArea)
        from .drive_design import DriveDesignPanel
        self.drive_design=DriveDesignPanel(self)
        # The panel (ranking table + budget text) is tall; inside a scroll area it can never force the bottom dock
        # area taller than the operator makes it, so the 3D view keeps its height when DRIVE DESIGN is shown.
        drive_scroll=QScrollArea();drive_scroll.setObjectName('driveDesignScroll');drive_scroll.setWidgetResizable(True)
        drive_scroll.setFrameShape(QFrame.Shape.NoFrame);drive_scroll.setWidget(self.drive_design);drive_scroll.setMinimumHeight(60)   # scrolls: at 1100x650 the open panel must fit under the 3D workspace
        self.drive_dock=self.dock('DRIVE DESIGN · antenna drive sizing (engineering layer)',drive_scroll,Qt.DockWidgetArea.BottomDockWidgetArea)
        self.drive_dock.setObjectName('driveDesignDock')
        from .advanced import AdvancedModePanel
        self.advanced_panel=AdvancedModePanel(self)
        adv_scroll=QScrollArea();adv_scroll.setObjectName('advancedModeScroll');adv_scroll.setWidgetResizable(True)
        adv_scroll.setFrameShape(QFrame.Shape.NoFrame);adv_scroll.setWidget(self.advanced_panel);adv_scroll.setMinimumHeight(120)
        self.advanced_dock=self.dock('ADVANCED ENGINEERING MODE',adv_scroll,Qt.DockWidgetArea.RightDockWidgetArea)
        self.advanced_dock.setObjectName('advancedModeDock')
        self.inspect(self.project.graph.components[0])

    def make_actions(self):
        menu=self.file_menu;toolbar=self.addToolBar('Project / simulation');toolbar.setMovable(False)
        for name,callback in [('New',self.new),('Open',self.open_dialog),('Save',self.save_dialog),('Run',self.run),('Pause',self.pause),('Resume',self.resume),('Stop',self.stop),('Reset',self.reset)]:
            action=QAction(name,self);action.triggered.connect(lambda checked=False,cb=callback:self.safe(cb));toolbar.addAction(action);self.actions[name]=action
            if name in ('New','Open','Save'): menu.addAction(action)
        self.actions['Save As']=menu.addAction('Save As…',lambda:self.safe(lambda:self.save_dialog(True)))
        self.actions['Replay']=menu.addAction('Replay CSV…',lambda:self.safe(self.replay_dialog))
        menu.addAction('Open Log',lambda:self.safe(self.open_log))
        export=self.export_menu
        export.addAction('CSV + metadata…',lambda:self.acknowledged('EXPORT CSV',lambda:self.export('csv')))
        export.addAction('MATLAB MAT…',lambda:self.acknowledged('EXPORT MAT',lambda:self.export('mat')))
        export.addAction('Engineering report from stored run…',lambda:self.acknowledged('REPORT',self.export_engineering_report))
        export.addAction('Compare two stored runs…',lambda:self.acknowledged('COMPARE',self.compare_stored_runs))
        toolbar.addSeparator();toolbar.addWidget(QLabel('Presentation '));self.speed=QComboBox();self.speed.addItems(['0.25x','0.5x','1x','2x','5x','10x','MAX']);self.speed.setCurrentText('1x')
        self.speed.setToolTip('Presentation speed cap.\nLIVE: caps the solver at <= N x real time; it cannot make the solver faster. When the measured '
                              'real-time factor (RTF, shown in the heartbeat) is below N the setting has no effect and the view runs at the solver pace. '
                              'MAX = unthrottled.\nREPLAY: playback rate of saved samples; MAX = 10x.')
        self.controller.set_speed(1.);self.speed.currentTextChanged.connect(self._speed_changed);toolbar.addWidget(self.speed)
        toolbar.addWidget(QLabel(' End [s] '));self.duration=QLineEdit('20');self.duration.setMaximumWidth(62);self.duration.editingFinished.connect(self.set_duration);toolbar.addWidget(self.duration)
        self.clock=QLabel('  t 0.000 s / 20 s   dt 0.002 s');toolbar.addWidget(self.clock)
        self.run_toolbar=toolbar;toolbar.setObjectName('runToolbar')
        self.addToolBarBreak()
        toolbar=self.addToolBar('Optional visual tools');toolbar.setObjectName('visualToolsToolbar');toolbar.setMovable(False)
        self.view_menu.addAction(toolbar.toggleViewAction());toolbar.hide()
        toolbar.addWidget(QLabel(' Visualization '))
        self.visualization=QComboBox()
        self.visualization.addItem('Qt Quick 3D','ENGINEERING')
        self.visualization.setToolTip('Product renderer. Unreal is developer-only and is not started by Run.')
        self.visualization.currentIndexChanged.connect(self._select_visualization)
        toolbar.addWidget(self.visualization)
        self.visual_status=QLabel('  Qt Quick 3D')
        toolbar.addWidget(self.visual_status)
        for view in ('Maritime','Antenna','Earth/Orbit','Engineering'):
            button=QPushButton(view)
            button.clicked.connect(lambda checked=False, name=view: self._select_view(name))
            toolbar.addWidget(button)
        camera_presets=QComboBox()
        camera_presets.addItems(['Fit Vessel','Bow','Stern','Orbit / Pan / Zoom'])
        camera_presets.setToolTip('Fit uses active vessel bounds. Orbit mode leaves native viewport mouse navigation free; Fit resets it.')
        camera_presets.activated.connect(lambda index: self._select_view(camera_presets.itemText(index)))
        toolbar.addWidget(camera_presets)
        audio=QPushButton('Audio')
        audio.clicked.connect(self._audio_settings)
        toolbar.addWidget(audio)
        from marine_sat_sim.application.operator_session import OperatorSession
        self.session=OperatorSession()
        self._owned_visualizer=None
        self._connect_timer=None
        self._prev_antenna=None
        self._last_alert_s=None
        self._prev_visible=None
        badge=QLabel('  MarineSat');badge.setStyleSheet('color:#51b8f4;font-weight:600;');toolbar.addWidget(badge)

    def safe(self,callback):
        try:return callback()
        except Exception as exc:self.report_error('Operation could not be completed',exc)
    def acknowledged(self,name,callback):
        """Menu QActions that do synchronous file IO (Export / Compare / Report) show the Feedback BUSY state
        before the handler runs and SUCCESS / FAILED after it (same states the toolbar buttons use)."""
        feedback=getattr(getattr(self,'motion',None),'feedback',None)
        if feedback is None:return self.safe(callback)
        errors=feedback.errors;feedback.show(f'{name} · WORKING…','#efc56a');feedback.label.repaint()
        try:result=self.safe(callback)
        finally:
            failed=feedback.errors>errors
            feedback.show(f'{name} · '+('FAILED — see log' if failed else 'FINISHED (see message line)'),'#ff8f80' if failed else '#65d69a',3000)
        return result
    def report_error(self,context,error,action=None):
        from .errors import report
        return report(self,context,error,action)
    def open_log(self):
        from .errors import log_path
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(log_path()))):
            raise OSError('The log viewer could not be opened')
    def busy_reason(self):
        installation=getattr(self,'installation',None)
        if installation and installation.active:return 'Finish or cancel the visual installation first.'
        if getattr(self,'_starting_science',False):return 'Run is starting; wait for the solver to start.'
        if self.controller.state in self.controller.ACTIVE or (self.controller.thread and self.controller.thread.is_alive()):
            return 'Stop the simulation and wait for it to finish before changing configuration.'
        experiments=getattr(self,'experiments',None)
        if experiments and experiments.active:return 'Cancel or finish the experiment first.'
        if experiments and experiments.export_thread and experiments.export_thread.is_alive():return 'Wait for the experiment export to finish.'
        workspace=getattr(self,'components_workspace',None)
        if workspace and workspace.comparison_job and workspace.comparison_job.active:return 'Cancel or finish the component comparison first.'
        dialog=getattr(self,'_parametric_dialog',None)
        if dialog and dialog.worker and dialog.worker.isRunning():return 'Wait for the configuration run to finish, or cancel it in the Component Library window.'
        startup=getattr(self,'_runtime_startup',None)
        if startup and not startup.done.is_set():return 'Wait for visualization startup/cancellation to finish.'
        if self.drive_design_busy():return 'Wait for the DRIVE DESIGN comparison to finish first, or cancel it (CANCEL COMPARISON in the DRIVE DESIGN panel, Components > Cancel DRIVE DESIGN comparison, Ctrl+K drive.cancel): a cancelled comparison has no result.'
        return ''
    def cancel_drive_comparison(self):
        """Stops the DRIVE DESIGN BASELINE vs CANDIDATE comparison at its next solver tick; a cancelled comparison has no result."""
        from marine_sat_sim.drive_design.experiment import cancel_comparison
        if not self.drive_design_busy() or not cancel_comparison():raise ValueError('No DRIVE DESIGN comparison is running')
        self.message('INFO','DRIVE DESIGN comparison: cancellation requested; the comparison ends without a result.')
    def drive_design_busy(self):
        """DRIVE DESIGN comparison thread (two headless physics runs) is part of the busy model."""
        panel=getattr(self,'drive_design',None)
        try:return bool(getattr(panel,'busy',lambda:False)())
        except Exception:return False
    def require_idle(self):
        reason=self.busy_reason()
        if reason:raise ValueError(reason)
    def require_editable(self):
        self.require_idle()
        if self.replay is not None:raise ValueError('Reset replay before changing physical configuration.')
    def check_renderer(self):
        if self.viewport.status()==self.viewport.Status.Error:
            detail='\n'.join(e.toString() for e in self.viewport.errors())
            self.report_error('3D view could not initialize',RuntimeError(detail),
                'The project and numerical tools remain available. Restore missing scene resources, then use View → Retry 3D initialization.')
        elif not self.viewport.vessel_mesh_ok:
            from marine_sat_sim.visualization.research_vessel_mesh import LEGACY_ID
            if getattr(self.viewport,'visual_vessel_id',None)==LEGACY_ID:
                from .errors import application_log
                application_log().info('The Research Vessel II model is not distributed; the 3D view uses the generic procedural hull.')
            else:
                self.report_error('Vessel visual resource is unavailable',FileNotFoundError('Vessel mesh'),
                    'The fallback view is explicitly marked. Restore the visual resources and reopen the application; numerical inputs are unchanged.')
    def retry_renderer(self):
        self.viewport.setSource(QUrl.fromLocalFile(str(Path(__file__).with_name('scene.qml'))))
        self.check_renderer()
    def refresh_component_activity(self):
        """The open Component Inspector re-reads what the run record says ran (its typed values are not touched)."""
        refresh=getattr(self.inspector.widget(),'refresh_lifecycle',None)
        if refresh is not None:refresh()
    def _tick_safely(self):
        run=getattr(self,'active_run',None);signature=(id(run),getattr(run,'state',None),id(getattr(run,'manifest',None)))
        if signature!=getattr(self,'_activity_signature',None):
            self._activity_signature=signature
            try:self.refresh_component_activity()
            except Exception as exc:self.message('WARNING',f'Component Inspector run state not refreshed: {exc}')
        if getattr(self,'_display_failed',False):
            run_gate.finish(self)
            self.update_controls()
            return
        try:self.tick()
        except Exception as exc:
            self._display_failed=True
            self.report_error('Live display update stopped',exc,'Stop the simulation if active, then use Reset to restore the display. Saved results remain available.')
    @staticmethod
    def _enable(control,enabled,reason):
        """Control-state rule: every DISABLED control (QAction or QWidget) carries 'Disabled: <reason>' as its
        tooltip / status tip; when re-enabled the original tooltip is restored."""
        enabled=bool(enabled)
        if control.isEnabled()!=enabled or control.property('disabledReason')!=(None if enabled else reason):
            if not enabled:
                if control.property('normalTip') is None:control.setProperty('normalTip',control.toolTip())
                tip='Disabled: '+(reason or 'not available now');control.setToolTip(tip);control.setProperty('disabledReason',reason)
                if hasattr(control,'setStatusTip'):control.setStatusTip(tip)
            else:
                control.setToolTip(control.property('normalTip') or '');control.setProperty('disabledReason',None)
                if hasattr(control,'setStatusTip'):control.setStatusTip('')
            control.setEnabled(enabled)
    def set_slider_enabled(self,enabled):
        self._enable(self.slider,enabled,'no replay loaded — File > Replay CSV… loads exact saved samples')
    def _speed_changed(self,text):
        self.controller.set_speed(None if text=='MAX' else float(text[:-1]))
        if getattr(self,'replay',None) is not None and text=='MAX':self.message('INFO','Replay MAX = 10x playback of saved samples')
    def update_controls(self):
        reason=self.busy_reason();busy=bool(reason)
        locked=busy or self.replay is not None
        if self.locked!=locked:self.set_locked(locked)
        replay_reason='replay loaded — Reset replay first'
        for name in ('New','Open','Replay'):
            self._enable(self.actions[name],not busy,reason)
        advanced_reason=self.advanced_panel.run_block_reason() if hasattr(self,'advanced_panel') else None
        self._enable(self.actions['Run'],not busy and not advanced_reason and (self.replay is None or not self.replay.playing),reason or advanced_reason or 'replay is already playing')
        self._enable(self.actions['Pause'],self.replay.playing if self.replay else self.controller.state=='RUNNING',
                     'replay is not playing' if self.replay else f'no RUNNING simulation (state {self.controller.state})')
        self._enable(self.actions['Resume'],not self.replay.playing if self.replay else self.controller.state=='PAUSED',
                     'replay is already playing' if self.replay else f'no PAUSED simulation (state {self.controller.state})')
        self._enable(self.actions['Stop'],self.replay is not None or self.controller.state in self.controller.ACTIVE,f'nothing to stop (state {self.controller.state})')
        self._enable(self.actions['Reset'],not busy,reason)
        for widget in getattr(self,'scientific_selectors',{}).values():self._enable(widget,not locked,reason or replay_reason)
        if hasattr(self,'quick_access'):self.quick_access.sync_enabled(reason or (replay_reason if self.replay is not None else ''))
    def message(self,level,text):
        self.console.appendPlainText(f'{level}  {text}');self.statusBar().showMessage(f'{level}: {text}',10000)
        from .errors import application_log
        application_log().log({'ERROR':40,'WARNING':30}.get(level,20),text)
    def mark_dirty(self):
        if hasattr(self,'builder') and self.builder.loading:return
        self.dirty=True;self.setWindowTitle(f'MarineSat Engineering Simulator — {self.project.name} *')
        if hasattr(self,'explorer'):self.refresh_explorer()
        strip=getattr(self,'active_config_strip',None)
        if strip is not None:strip.schedule()
    def refresh_explorer(self):
        self.explorer.clear()
        for c in self.project.graph.components:
            item=QTreeWidgetItem(self.explorer,[c.label]);item.setData(0,Qt.ItemDataRole.UserRole,c.id)
    def refresh_inspector(self):
        """Conditions / Inspector changed a parameter of the component the Inspector shows: the page shows it too. A page with typed, unapplied values is left alone."""
        c=getattr(self,'_inspected',None);state=getattr(self,'_inspector_edits',None)
        if c is None or not state or state['commit'] is None or state['label']!=c.label or c.type not in ('ocean','wind','satellite') or run_gate.inspector_changes(self):return
        specs={spec.name:spec for spec in REGISTRY[c.type].parameters}
        try:
            for editor,_ in state['editors']:
                spec=specs.get(editor.objectName())
                if spec is not None:editor.setText(str(to_display(c.parameters[spec.name],spec.unit)))
        except RuntimeError:return          # the page was replaced
        run_gate.rebase_inspector(self)
    def inspect(self,c):
        self._inspected=c
        if hasattr(self,'components_workspace'):
            from marine_sat_sim.components.catalog import assembly_for
            if c.id in assembly_for(self.components_workspace.current_project()).instances:
                from .components import inspector
                self.components_workspace.select(c.id);self.viewport.select_component(c.id)
                panel=inspector(self,c);self.inspector.setWidget(panel)
                run_gate.track_inspector(self,c.label,[e for e in panel.findChildren(QLineEdit) if e.objectName().startswith('physics_')]);return
        panel=QWidget();form=QFormLayout(panel);form.setContentsMargins(12,12,12,12)
        title=QLabel(c.label);title.setStyleSheet('font-size:17px;font-weight:600;');form.addRow(title)
        badge=QLabel('SYNTHETIC  ·  NOT PHYSICALLY VALIDATED');badge.setWordWrap(True);badge.setStyleSheet('color:#cba66b');form.addRow(badge)
        editors={};category=None
        for spec in REGISTRY[c.type].parameters:
            if category!=spec.category:
                category=spec.category;heading=QLabel(category.upper());heading.setStyleSheet('color:#789fb9;font-weight:600;padding-top:8px');form.addRow(heading)
            value=to_display(c.parameters[spec.name],spec.unit)
            editor=QLineEdit(str(value));editor.setReadOnly(not spec.editable or self.locked);editor.setAlignment(Qt.AlignmentFlag.AlignRight)
            editor.setObjectName(spec.name)
            editor.setToolTip(f'{PROPERTY_HELP.get(spec.name,spec.description)}\nInternal: {spec.name} [{spec.unit}]\nType: {type(spec.value).__name__}  SI min: {spec.minimum}  SI max: {spec.maximum}\nSource: {spec.provenance}');editors[spec.name]=editor
            label=QLabel(property_label(spec.name));label.setWordWrap(True);form.addRow(label)
            field=QWidget();fl=QHBoxLayout(field);fl.setContentsMargins(0,0,0,5);fl.addWidget(editor,1);unit=QLabel(display_unit(spec.unit));unit.setMinimumWidth(48);fl.addWidget(unit);form.addRow(field)
        apply=QPushButton('Apply parameters');form.addRow(apply);apply.setObjectName('apply_parameters')
        editable=any(p.editable for p in REGISTRY[c.type].parameters);apply.setProperty('editable',editable)
        self._enable(apply,not self.locked and editable,(self.busy_reason() or 'replay loaded — reset replay before editing parameters') if self.locked
                     else 'this component has no editable parameters in this version')
        notice=QLabel(f'Read-only values are fixed by the verified backend. General graph compilation and arbitrary plant editing are not available in package v{VERSION}.');notice.setWordWrap(True);notice.setStyleSheet('color:#88a1b4;');form.addRow(notice)
        def commit():
            self.require_editable()
            candidate=dict(c.parameters)
            for spec in REGISTRY[c.type].parameters:
                if spec.editable:
                    raw=editors[spec.name].text();value=raw if isinstance(spec.value,str) else from_display(parse_decimal(raw),spec.unit)
                    spec.validate(value);candidate[spec.name]=int(value) if isinstance(spec.value,int) else value
            c.parameters=candidate;self.mark_dirty()
            if c.type in ('ocean','wind','satellite'):
                self.message('INFO',f'{c.label} parameters changed; next run uses new snapshot')
            else:
                self.message('INFO',f'{c.label} stored on the graph. This editor does not change the executable plant. Replace the component in the catalog to change a motor, gearbox, or encoder.')
            self.refresh_summary();run_gate.rebase_inspector(self)
            if c.type in ('ocean','wind','satellite') and getattr(self,'motion',None) is not None:self.motion.conditions.sync_from_project()   # the toolbar boxes show what is now active
        def commit_clicked():
            try:commit()
            except ValueError as exc:self.message('ERROR',str(exc));QMessageBox.warning(self,'Invalid parameter',str(exc))
        apply.clicked.connect(commit_clicked);self.inspector.setWidget(panel)
        run_gate.track_inspector(self,c.label,list(editors.values()),commit)
    def refresh_summary(self):
        self.refresh_scientific_composition()
        values={c.type:c.parameters for c in self.project.graph.components}
        if 'ocean' in values and 'satellite' in values:
            mode=None if self.project.asset_composition is None else self.project.asset_composition.execution_mode
            if mode=='SYNTHETIC_HYDRO_SGP4_REFERENCE':
                c=self.project.asset_composition
                target=(c.assets['ConstellationDefinition'].asset_id if 'ConstellationDefinition' in c.assets
                        else c.assets['SatelliteDefinition'].asset_id if 'SatelliteDefinition' in c.assets else 'SGP4')
                self.sea_label.setText(f'Hs {values["ocean"]["hs_m"]} m / Tp {values["ocean"]["tp_s"]} s · SGP4 {target} · {c.simulation_start_utc or ""}')
            else:
                self.sea_label.setText(f'Hs {values["ocean"]["hs_m"]} m / Tp {values["ocean"]["tp_s"]} s · GEO {values["satellite"]["longitude_deg"]}°')
    def refresh_scientific_composition(self,project=None):
        if not hasattr(self,'scientific_composition'):return
        from marine_sat_sim.application.modular import composition_summary
        active=project or self.project
        self.scientific_composition.setPlainText(active.name+'\n\n'+'\n\n'.join(
            key+'\n'+value for key,value in composition_summary(active).items()))
    def apply_scientific_role(self,kind):
        if not hasattr(self,'scientific_selectors'):return
        from marine_sat_sim.application.modular import apply_composition_choice
        selection=self.scientific_selectors[kind].currentData() or ''
        try:
            self.require_editable()
            apply_composition_choice(self.project,kind,selection)
            if selection and not selection.startswith('REFERENCE_ONLY:') and kind in ('SatelliteDefinition','ConstellationDefinition'):
                self.mark_dirty()
                other='ConstellationDefinition' if kind=='SatelliteDefinition' else 'SatelliteDefinition'
                if other in self.scientific_selectors:
                    combo=self.scientific_selectors[other]
                    combo.blockSignals(True);combo.setCurrentIndex(0);combo.blockSignals(False)
        except ValueError as exc:
            self.message('WARNING',str(exc))
            combo=self.scientific_selectors[kind]
            combo.blockSignals(True);combo.setCurrentIndex(0);combo.blockSignals(False)
        self.refresh_scientific_composition()
    def _set_display(self,key,value):
        """Persisted presentation key: the project is marked dirty only when the stored value really changes
        (looking around — camera, overlays, HUD — must not by itself produce 'Save project changes?')."""
        missing=object();current=self.project.display.get(key,DISPLAY_DEFAULTS.get(key,missing))
        if current is not missing and current==value:return False
        self.project.display[key]=value;self.mark_dirty();return True
    def change_camera(self,name):
        from marine_sat_sim.visualization.watch import normalize_camera
        name=name if name in ('Selected Component','TRACKING','ANTENNA TRACKING','WIND INSTRUMENT','SEA LEVEL') else normalize_camera(name)
        previous=self.project.display.get('camera')
        self.viewport.set_camera(name)
        if previous=='ANTENNA TRACKING' and name!='ANTENNA TRACKING' and getattr(self,'_radome_before_tracking',None) is not None:
            # Leaving ANTENNA TRACKING restores the radome choice the view had hidden.
            restore=self._radome_before_tracking;self._radome_before_tracking=None
            self.viewport.set_option('radome_visible',restore);self._set_display('radome_visible',restore)
            action=self.display_actions['radome_visible'];action.blockSignals(True);action.setChecked(restore);action.blockSignals(False)
        if name in ('TRACKING','ANTENNA TRACKING'):
            self.overlays.blockSignals(True);self.overlays.setChecked(True);self.overlays.blockSignals(False)
            self.viewport.set_overlays(True);self._set_display('overlays',True)
            keys=('target_visible','boresight_visible','satellite_marker')+(('radome_visible',) if name=='ANTENNA TRACKING' else ())
            if name=='ANTENNA TRACKING' and previous!='ANTENNA TRACKING':
                self._radome_before_tracking=bool(self.project.display.get('radome_visible',DISPLAY_DEFAULTS.get('radome_visible',True)))
            for key in keys:
                if key=='radome_visible':   # viewport.set_camera already hides the radome for this view
                    self._set_display(key,False)
                    action=self.display_actions[key];action.blockSignals(True);action.setChecked(False);action.blockSignals(False);continue
                self._set_display(key,True)
                action=self.display_actions[key]
                action.blockSignals(True);action.setChecked(True);action.blockSignals(False)
        if name=='FREE' and self.viewport.rootObject():
            self.viewport.rootObject().setProperty('lastPreset','FREE')
        self._set_display('camera',name)
    def change_hud_mode(self,mode):
        self.viewport.set_option('hud_mode',mode)
        if mode=='PAPER':
            self.camera.blockSignals(True);self.camera.setCurrentText('ENGINEERING');self.camera.blockSignals(False)
            self.viewport.set_camera('ENGINEERING')
        self.project.display['hud_mode']=mode
    def viewport_fit(self):
        self.viewport.fit_vessel()
        self.camera.blockSignals(True);self.camera.setCurrentText('ENGINEERING');self.camera.blockSignals(False)
    def change_overlays(self,value):
        self.viewport.set_overlays(value);self._set_display('overlays',value)
    def change_display(self,key,value):
        self.viewport.set_option(key,value);self.last_count=-1;self._set_display(key,value)
    def select_unreal_visual(self,visual_id):
        from marine_sat_sim.application.vessel_visual_selection import set_visual
        selected=set_visual(self.project,visual_id)
        self._replay_visual_override=selected
        self.mark_dirty()
        self.send_unreal_state()
        self.message('INFO',selected+' · VISUAL_ONLY / NON_GEOMETRY_MATCHED')
    def connect_unreal(self):
        try:
            self.unreal_bridge.connect(timeout_s=.2)
            self.send_unreal_state()
        except OSError as exc:self.message('WARNING','Unreal disconnected: '+str(exc))
    def select_unreal_antenna(self,visual_id):
        from marine_sat_sim.application.antenna_visual_selection import set_visual
        selected=set_visual(self.project,visual_id)
        self.mark_dirty();self.send_unreal_state()
        self.message('INFO',selected+' · VISUAL_ONLY; scientific antenna unchanged')
    def set_unreal_radome(self,visible):
        from marine_sat_sim.application.antenna_visual_selection import set_radome
        set_radome(self.project,visible)
        self.mark_dirty();self.send_unreal_state()
    def send_unreal_state(self):
        if not self.unreal_bridge.connected or self.last_row is None:return
        from marine_sat_sim.application.vessel_visual_selection import project_render_state
        from marine_sat_sim.application.live_visual_state import enrich
        from marine_sat_sim.application.operator_session import VIEWS
        from marine_sat_sim.application.satellite_visual_selection import set_mode
        replay_config=getattr(self.replay,'next8_configuration',None) if self.replay is not None else None
        render_project=(replay_config.project if replay_config is not None else self.project).model_copy(deep=True)
        if getattr(self,'_replay_visual_override',None):
            from marine_sat_sim.application.vessel_visual_selection import set_visual
            set_visual(render_project,self._replay_visual_override)
        state=project_render_state(render_project,self.last_row)
        view=VIEWS[self.session.view]
        set_mode(render_project, view['space_view_mode'])
        state['camera']=view['unreal_camera']
        state['overlays']=bool(view['overlays'] and self.project.display.get('overlays', True))
        if self.session.view == 'ENGINEERING':
            state['radome_visible'] = False
        state=enrich(render_project, state, self.last_row)
        identity=self.project.display.get('selected_component_identity')
        if identity:
            from marine_sat_sim.visualization.component_identity import selection_event
            state['component_selection']=selection_event(identity)
        if replay_config is not None:
            from marine_sat_sim.parametric.presentation import visual_bindings
            from marine_sat_sim.visualization.solar_time import earth_sun
            state['earth_presentation']=earth_sun(replay_config.epoch_utc,self.last_row['time_s'])
            state['component_visual_bindings']=visual_bindings(replay_config)
        paused=self.session.state=='PAUSED' or self.controller.state=='PAUSED'
        self.unreal_bridge.send_state(state, paused=paused, simulation_authoritative=True)
    def _select_visualization(self):
        try:
            self.session.select_backend(self.visualization.currentData())
        except Exception as exc:
            self.message('WARNING', str(exc))
            return
        self.project.display['visualization_backend']=self.session.backend
        self.mark_dirty()
        self._sync_visual_status()
        if self.session.backend=='HIGH_FIDELITY_UNREAL':
            self.message('WARNING','Unreal is not started from the product workflow. Use Show Unreal window only as a developer tool. Run stays in Qt.')
    def _select_view(self, label):
        qt={'Maritime':'FOLLOW','Fit Vessel':'ENGINEERING','Antenna':'ANTENNA','Earth/Orbit':'ENGINEERING','Engineering':'ENGINEERING',
            'Bow':'BOW','Stern':'STERN','Orbit / Pan / Zoom':'FREE'}
        if label=='Fit Vessel':
            self.viewport.fit_vessel()
        elif label in qt:
            self.camera.setCurrentText(qt[label])
        name={'Maritime':'MARITIME','Fit Vessel':'MARITIME','Antenna':'ANTENNA','Earth/Orbit':'EARTH_ORBIT','Engineering':'ENGINEERING',
              'Bow':'BOW','Stern':'STERN','Orbit / Pan / Zoom':'FREE'}[label]
        self.session.set_view(name)
        self._set_display('operator_view',name)
        if self.session.backend=='HIGH_FIDELITY_UNREAL':
            self.send_unreal_state()
        self.message('INFO', qt.get(label, name)+' · presentation camera only')
    def _sync_visual_status(self):
        if hasattr(self,'visual_status'):
            if self.session.backend!='HIGH_FIDELITY_UNREAL':
                self.visual_status.setText('  Qt Quick 3D')
                self.visual_status.setToolTip('Product renderer. Unreal is not required.')
                return
            label=self.session.status_label()
            ready=getattr(self,'_desktop_visual_ready',False)
            state='VISUAL READY · separate window' if ready and label in ('LIVE','PAUSED') else 'CONNECTED · checking window' if label in ('LIVE','PAUSED','CONNECTING...') else 'STARTING' if label=='STARTING...' else label
            self.visual_status.setText('  DEVELOPER UNREAL '+state)
            self.visual_status.setToolTip(self.session.last_error or self.session.runtime_mode)
            runtime=getattr(self,'_visual_runtime_status',{})
            if runtime and hasattr(self,'unreal_target_label'):
                config=getattr(self.replay,'next8_configuration',None) if self.replay else None
                hydro=config.system.hydrodynamics.model if config else 'Existing project hydro (see Scientific Composition)'
                self.unreal_target_label.setText('Local Engineering preview — Unreal is a separate window. VISUAL VESSEL: '+str(runtime.get('active_visual') or 'awaiting first state')+' | HYDRODYNAMIC MODEL: '+hydro+' | NON-GEOMETRY-MATCHED')
    def _audio_settings(self):
        """Simple engineering audio settings: master, mute and three categories."""
        from marine_sat_sim.application.audio_presentation import store_settings
        from marine_sat_sim.application.engineering_audio import CATEGORIES, engineering_settings
        settings=engineering_settings(self.project.display)
        dialog=QMessageBox(self)
        dialog.setWindowTitle('Engineering audio')
        dialog.setText('Representative presentation audio. Not measured acoustics; does not modify the scientific model.')
        dialog.setStandardButtons(QMessageBox.StandardButton.Save|QMessageBox.StandardButton.Cancel)
        box=QWidget();form=QFormLayout(box);sliders={}
        for category in CATEGORIES:
            slider=QSlider(Qt.Orientation.Horizontal);slider.setRange(0,100)
            slider.setValue(int(round(settings[category]*100)));form.addRow(category.title(),slider);sliders[category]=slider
        mute=QCheckBox('Mute');mute.setChecked(settings['mute']);form.addRow(mute)
        dialog.layout().addWidget(box,1,1)
        self._audio_dialog=dict(dialog=dialog,sliders=sliders,mute=mute)
        if dialog.exec()!=QMessageBox.StandardButton.Save:
            return
        stored=store_settings(self.project,{**settings,**{key:sliders[key].value()/100 for key in CATEGORIES},'mute':mute.isChecked()})
        self.mark_dirty();self.audio.apply_settings(self.project.display)
        self.message('INFO','Audio settings saved · master '+str(stored['MASTER'])+(' · muted' if stored['mute'] else ''))
    def _apply_audio(self, row, paused):
        """Route telemetry to the central EngineeringAudioManager (presentation only)."""
        audio=getattr(self,'audio',None)
        if audio is None:return
        replay=getattr(self,'replay',None)
        active=row is not None and not paused and (self.controller.state=='RUNNING' or (replay is not None and replay.playing))
        tracking=None
        if row is not None:
            from marine_sat_sim.visualization.service_sequence import tracking_readout
            tracking=tracking_readout(row,getattr(self.viewport,'tracking_policy',{}))
        # Sea state and gear ratios come from the run metadata (configuration), not from telemetry rows.
        metadata=(replay.metadata if replay is not None else self.controller.metadata) or {}
        configuration=metadata.get('configuration') or {}
        hs_m=(configuration.get('waves') or {}).get('hs_m')
        gear_ratios=None
        axes=configuration.get('axes')
        if isinstance(axes,list) and len(axes)>=2:
            try:gear_ratios={'az':axes[0]['gearbox']['ratio'],'el':axes[1]['gearbox']['ratio']}
            except (KeyError,TypeError):gear_ratios=None
        audio.telemetry(row,active,tracking,hs_m=hs_m,gear_ratios=gear_ratios)
    def _release_visualizer(self):
        self._desktop_visual_ready=False
        startup=getattr(self,'_runtime_startup',None)
        if startup is not None:startup.cancel()
        pid=self.session.stop() if self.session.state not in ('IDLE','STOPPED') else None
        if self._owned_visualizer is not None:
            if pid is None:
                pid=self._owned_visualizer.pid if self._owned_visualizer.owned else None
            if self._owned_visualizer.owned:
                self._owned_visualizer.stop()
            self._owned_visualizer=None
        self.unreal_bridge.close()
        self._sync_visual_status()
        return pid
    def _visual_failure(self, text):
        if self._owned_visualizer is not None and self._owned_visualizer.owned:
            self._owned_visualizer.stop()
            self._owned_visualizer=None
        self.session.visualizer_failed(text)
        self._sync_visual_status()
        self.message('ERROR', text)
        box=QMessageBox(self)
        box.setWindowTitle('Visualization failed')
        box.setText(text)
        retry=box.addButton('Retry Visualization', QMessageBox.ButtonRole.AcceptRole)
        engineering=box.addButton('Continue Engineering View', QMessageBox.ButtonRole.ActionRole)
        stop=box.addButton('Stop Simulation', QMessageBox.ButtonRole.RejectRole)
        box.exec()
        clicked=box.clickedButton()
        choice='STOP'
        if clicked is retry:
            choice='RETRY'
        elif clicked is engineering:
            choice='ENGINEERING'
        result=self.session.choose(choice)
        if choice=='ENGINEERING':
            self.visualization.blockSignals(True)
            self.visualization.setCurrentIndex(0)
            self.visualization.blockSignals(False)
        self._sync_visual_status()
        if result=='RUN_SCIENCE':
            if getattr(self,'_visualizer_replay_only',False) or self.replay is not None:
                self._visualizer_replay_only=False;self.tabs.setCurrentIndex(2)
                self.message('INFO','Recorded replay retained in Engineering View; no replacement scientific run started')
            else:self._start_science_for_session()
        elif result=='LAUNCH':
            self._launch_high_fidelity()
    def _launch_high_fidelity(self):
        from marine_sat_sim.visualization.unreal_launcher import launch_plan
        from marine_sat_sim.visualization.runtime_startup import RuntimeStartup
        try:
            pending=getattr(self,'_runtime_startup',None)
            if pending is not None and not pending.done.is_set():return
            plan=launch_plan(ROOT, self.project.display.get('unreal_window_mode','WINDOWED'))
            self.session.runtime_mode=plan['mode']
            self.message('INFO','Launching Unreal '+plan['mode']+' on 127.0.0.1:17890')
            self._runtime_startup=RuntimeStartup(plan).start()
        except Exception as exc:
            self._visual_failure(str(exc))
            return
        if self._connect_timer is None:
            self._connect_timer=QTimer(self)
            self._connect_timer.setInterval(100)
            self._connect_timer.timeout.connect(self._poll_visualizer)
        self._connect_timer.start()
        self._sync_visual_status()
    def _poll_visualizer(self):
        if self.session.state!='STARTING_VISUALIZER':
            if self._connect_timer:self._connect_timer.stop()
            return
        job=self._runtime_startup
        if not job.done.is_set():
            if job.phase=='CONNECTED':self.visual_status.setText('  UNREAL CONNECTED · waiting for scene/window')
            return
        if self._connect_timer:self._connect_timer.stop()
        if job.error:self._visual_failure(job.error);return
        job.claimed=True
        self._owned_visualizer=job.process
        self.unreal_bridge.close();self.unreal_bridge._sock=job.socket
        self.session.visualizer_launched(job.process.pid,self.session.runtime_mode,owned=job.process.owned)
        try:self._present_visualizer()
        except Exception as exc:
            self.session.last_error=str(exc);self._sync_visual_status()
            self.message('ERROR','CONNECTED, not VISUAL READY: '+str(exc));return
        self.session.connected()
        self._sync_visual_status()
        self.message('INFO','High-fidelity view connected. Scientific time is authoritative.')
        if getattr(self,'_visualizer_replay_only',False):
            self._visualizer_replay_only=False
            self.send_unreal_state()
        else:self._start_science_for_session()
    def connect_visualizer_for_replay(self):
        if self.unreal_bridge.connected:
            self._present_visualizer()
            if self.session.state=='CONNECTING':self.session.connected()
            self.send_unreal_state();self._sync_visual_status();return
        if self.controller.state in self.controller.ACTIVE:raise ValueError('Stop the live run before replay visualization')
        self._release_visualizer()
        self.session.select_backend('HIGH_FIDELITY_UNREAL')
        self._visualizer_replay_only=True
        self.session.begin();self._launch_high_fidelity()
    def _present_visualizer(self):
        from marine_sat_sim.visualization.desktop_window import present_window
        from marine_sat_sim.visualization.runtime_transport import runtime_status
        from marine_sat_sim.visualization.runtime_startup import scene_is_ready
        self._desktop_visual_ready=False
        status=runtime_status(self.unreal_bridge._sock)
        self._visual_runtime_status=status
        if not scene_is_ready(status):
            raise RuntimeError('CONNECTED but runtime scene is not visual-ready: '+str(status))
        process=self._owned_visualizer
        if process is None or status.get('pid')!=process.pid:raise RuntimeError('Runtime/window ownership identity mismatch')
        window=present_window(process.pid)
        self._desktop_visual_ready=True
        self.message('INFO','Unreal visible desktop target: '+str(window)+' · scene '+str(status.get('map_name')))
    def _show_configuration_errors(self, findings):
        lines=[]
        for item in findings:
            lines.append(f'{item.status}  {item.component} / {item.field}\n{item.reason}'+(f'\n{item.action}' if item.action else ''))
        box=QMessageBox(self)
        box.setWindowTitle('Configuration rejected')
        box.setIcon(QMessageBox.Icon.Warning)
        box.setText('The solver was not started.')
        box.setInformativeText(lines[0] if lines else 'Validation failed.')
        box.setDetailedText('\n\n'.join(lines))
        box.exec()
    def confirm_pending(self,action='RUN'):
        """The one gate before a run: typed, unapplied edits are applied, knowingly ignored or the run is cancelled (gui/run_gate.py)."""
        return run_gate.confirm(self,action)
    def _start_science_for_session(self):
        """Run from a visualization path: when the gate cancels, the operator session must not stay live with no science behind it."""
        if not self._start_science():
            self.session.stop();self._sync_visual_status()
    def _start_science(self):
        """Compile and start the run. The compile/validation/spawn work (formerly ~1 s on the UI
        thread) runs on a short-lived worker thread; the identical calls and objects are used,
        only the thread changes. Errors are reported back on the UI thread."""
        from marine_sat_sim.engineering.errors import ConfigurationError
        from marine_sat_sim.engineering.importer import import_project
        if getattr(self,'_starting_science',False):
            self.message('WARNING','Run is already starting');return False
        panel=getattr(self,'advanced_panel',None)
        blocked=panel.run_block_reason() if panel is not None else None
        if blocked:
            self.message('ERROR',blocked+' · Solver not started (select HISTORICAL to run the frozen baseline path).');return False
        if not self.confirm_pending('RUN'):return False
        import threading
        self._starting_science=True;self.run_start_wall=time.perf_counter()
        self.tabs.setCurrentIndex(2);self.set_locked(True)
        # Deep copy for the worker: camera / display handlers on the UI thread may still write project.display
        # while import_project serialises the model (identical content; only the object differs).
        project=self.project.model_copy(deep=True);controller=self.controller
        run_gate.capture(self,project)                     # the manifest of this copy; fixed for the whole run
        from .advanced import advanced_spec_for_run
        advanced=advanced_spec_for_run(project)            # None in HISTORICAL; the importer drops display, so the spec travels here only
        if advanced is not None:self.message('WARNING','ADVANCED ENGINEERING MODE run (explicitly selected; not the historical baseline path)')
        if hasattr(self,'drive_design') and hasattr(self.drive_design,'set_run_record'):
            try:
                from marine_sat_sim.drive_design.apply import active_record
                self.drive_design.set_run_record(active_record(project))      # drive the analysed rows will come from (D-06)
            except Exception:
                pass
        def work():
            try:
                from marine_sat_sim.drive_design.apply import configure as apply_drive_design
                config=apply_drive_design(import_project(project),project)   # applied DRIVE DESIGN -> role overrides (explicit user action earlier)
                if advanced is None:controller.start_configuration(config)                 # HISTORICAL: unchanged call
                else:controller.start_configuration(config,advanced=advanced)              # AdvancedSimulationController (resolve fails closed)
                self._start_result.emit(('OK',config))
            except ConfigurationError as exc:
                self._start_result.emit(('CONFIG',exc))
            except Exception as exc:
                self._start_result.emit(('ERROR',exc))
        threading.Thread(target=work,name='MarineSatRunStart',daemon=True).start()
        return True
    def _science_started(self,result):
        kind,value=result;self._starting_science=False
        self.run_start_ms=(time.perf_counter()-getattr(self,'run_start_wall',time.perf_counter()))*1000
        if kind=='OK':
            self.engineering_configuration=value
            self.last_count=-1;self.event_cursor=0;self.analysis.clear_time=-1
            run_gate.started(self)
            return
        run_gate.start_failed(self)
        self.set_locked(False)
        if kind=='CONFIG':
            self._show_configuration_errors(value.findings)
            self.message('ERROR','Configuration rejected. Solver not started.')
        else:
            self.report_error('Simulation could not start',value)
    def run(self):
        if self.components_workspace.comparison_job and self.components_workspace.comparison_job.active:
            self.message('WARNING','Wait for the component comparison before starting another run');return
        if self.experiments.active:
            self.message('WARNING','Wait for the batch before starting an interactive run');return
        dialog=getattr(self,'_parametric_dialog',None)
        if dialog is not None and dialog.authoritative:
            dialog.show();dialog.raise_();dialog.safe(dialog.run_config);return
        self.require_idle()
        if self.replay is not None:self.replay.playing=True;return
        if not self._start_science():
            return
        if self.session.backend=='HIGH_FIDELITY_UNREAL':
            self.message('WARNING','Run does not launch Unreal. Science uses the Qt engineering view. Unreal is a developer tool and was not started.')
        elif self.session.state in ('IDLE','STOPPED','ERROR'):
            self.session.begin()
        self._sync_visual_status()
    def open_visual_demo(self,case):
        if self.controller.state in self.controller.ACTIVE:
            self.message('WARNING','Stop the active simulation before loading a replay');return
        path=ROOT/'outputs/gui_milestone_0_4_1/visual_demos'/f'{case}.csv'
        if path.exists():self.safe(lambda:self.load_replay(path))
        else:self.message('WARNING','Generate the 0.4.1 visual demo evidence first; no substitute data will be displayed')
    def fullscreen_scene(self):
        if self.fullscreen_snapshot is not None:self.restore_scene();return
        # Never reparent QQuickWidget across native windows: on D3D that can
        # invalidate an in-flight render target and crash during Escape/restore.
        chrome=[*self.findChildren(QDockWidget),*self.findChildren(QToolBar),self.menuBar(),self.statusBar(),self.tabs.tabBar()]
        self.fullscreen_snapshot=(self.saveGeometry(),[(widget,widget.isVisible()) for widget in chrome])
        for widget in chrome:widget.hide()
        self.tabs.setCurrentIndex(2);self.escape_scene.setEnabled(True);self.showFullScreen();self.last_count=-1
    def restore_scene(self):
        if self.fullscreen_snapshot is None:return
        geometry,chrome=self.fullscreen_snapshot;self.fullscreen_snapshot=None;self.escape_scene.setEnabled(False)
        self.showNormal();self.restoreGeometry(geometry)
        for widget,visible in chrome:widget.setVisible(visible)
        self.last_count=-1
    def capture_scene(self):
        path,_=QFileDialog.getSaveFileName(self,'Capture 3D — use Display to choose HUD/vectors','MarineSat_scene.png','PNG (*.png)')
        if path:
            if not self.viewport.grabFramebuffer().save(path):self.message('ERROR','Screenshot could not be saved')
            else:self.message('INFO','3D framebuffer captured with current HUD/vector settings')
    def set_duration(self):
        # The run gate's modal takes the focus from this field: that is no edit. APPLY AND RUN applies the typed value afterwards, the other buttons keep it pending.
        if getattr(self,'_run_gate_open',False):return
        # Run disables this field: focus leaves it and editingFinished fires with the value already applied. That is no edit to refuse.
        typed=self.duration.text()
        if not run_gate.differs(typed,str(self.project.duration_s)):return
        try:
            self.require_editable()
            value=parse_decimal(typed);candidate=self.project.model_copy(update={'duration_s':value})
            from marine_sat_sim.application.project import Project
            Project.model_validate_json(candidate.model_dump_json()).validate_project()
            if self.project.duration_s!=value:self.project.duration_s=value;self.mark_dirty()
            getattr(self,'_show_end_time',lambda:None)()
        except ValueError as exc:self.duration.setText(str(self.project.duration_s));self.report_error('Duration was not changed',exc)
    def _show_end_time(self):
        """The clock label names the End [s] of the project while no run is going (it kept the construction default after a project load or an edit)."""
        if self.controller.state not in self.controller.ACTIVE:self.clock.setText(f'  t 0.000 / {self.project.duration_s:g} s   dt {self.project.dt_s:g} s')
    def confirm_discard(self,allow_active=False):
        if not allow_active and self.busy_reason():
            self.report_error('Project change is unavailable',ValueError(self.busy_reason()));return False
        dialog=getattr(self,'_parametric_dialog',None)
        if dialog is not None:
            if dialog.worker and dialog.worker.isRunning():
                self.message('WARNING','Wait for the configuration run to finish');return False
            if dialog.configuration_dirty:
                answer=QMessageBox.question(self,'Unsaved configuration','Save the active component configuration before changing project/closing?',QMessageBox.StandardButton.Save|QMessageBox.StandardButton.Discard|QMessageBox.StandardButton.Cancel)
                if answer==QMessageBox.StandardButton.Cancel:return False
                if answer==QMessageBox.StandardButton.Save:
                    dialog.safe(dialog.save)
                    if dialog.configuration_dirty:return False
        if not allow_active and self.controller.state in self.controller.ACTIVE:
            self.message('WARNING','Stop the active worker before changing projects');return False
        if not self.dirty:return True
        answer=QMessageBox.question(self,'Unsaved project','Save project changes?',QMessageBox.StandardButton.Save|QMessageBox.StandardButton.Discard|QMessageBox.StandardButton.Cancel)
        if answer==QMessageBox.StandardButton.Cancel:return False
        if answer==QMessageBox.StandardButton.Save:self.save_legacy_project_dialog();return not self.dirty
        return True
    def is_working(self):
        """Everything that stops with the window, each as what is lost; [] = nothing. The one question Close asks."""
        work=[]
        controller=self.controller
        if getattr(self,'_starting_science',False):
            work.append('A run is starting: it stops before it reaches its end, and this run is not saved in the project file.')
        elif controller.state in controller.ACTIVE:
            work.append('A run is in progress. Closing stops it now: it does not reach its end, and this run is not saved in the project file.')
        experiments=getattr(self,'experiments',None)
        if experiments is not None and getattr(experiments,'active',False):
            work.append('An experiment batch is running: the active run and every queued run are cancelled. Retry can queue them again.')
        job=getattr(getattr(self,'components_workspace',None),'comparison_job',None)
        if job is not None and getattr(job,'active',False):
            work.append('A component comparison is running: it is cancelled and leaves no result.')
        return work
    def confirm_close_run(self):
        """Running work stops with the window: asked every time, also on a clean project. True = close."""
        work=MainWindow.is_working(self)
        if not work:return True
        answer=QMessageBox.question(self,'Run in progress','\n'.join(work)+'\n\nClose anyway?',QMessageBox.StandardButton.Close|QMessageBox.StandardButton.Cancel,QMessageBox.StandardButton.Cancel)
        return answer==QMessageBox.StandardButton.Close
    def confirm_close_compare(self):
        """A running BASELINE vs CANDIDATE: Close cancels it (closeEvent calls drive_design.cancel) and waits for its runs to stop, or the window stays open. True = cancel and close."""
        if not self.drive_design_busy():return True
        answer=QMessageBox.question(self,'Comparison in progress','BASELINE vs CANDIDATE is running two headless runs. Closing cancels the comparison (no result is kept) and waits until its runs stop at their next solver tick.\n\nCancel the comparison and close?',QMessageBox.StandardButton.Ok|QMessageBox.StandardButton.Cancel,QMessageBox.StandardButton.Cancel)
        return answer==QMessageBox.StandardButton.Ok
    def confirm_library_close(self,action):
        """An action that reinstalls the project closes the Component Library: unsaved work in it is asked about first. True = go on."""
        dialog=getattr(self,'_parametric_dialog',None)
        if dialog is None:return True
        if dialog.configuration_dirty:
            answer=QMessageBox.question(self,'Component Library is open',f'{action} reinstalls the project and closes the Component Library. Save its active configuration first?',QMessageBox.StandardButton.Save|QMessageBox.StandardButton.Discard|QMessageBox.StandardButton.Cancel)
            if answer==QMessageBox.StandardButton.Cancel:
                self.message('INFO',f'{action} cancelled · Component Library stays open');return False
            if answer==QMessageBox.StandardButton.Save:
                dialog.safe(dialog.save)
                if dialog.configuration_dirty:return False
        self.message('INFO',f'{action} closes the Component Library: the project configuration is the active one again')
        return True
    def install_project(self,project,path=None):
        """All or nothing. check_display refuses a file the panels cannot read before anything changes; whatever still fails half way restores the open project."""
        self.require_idle()
        run_gate.finish(self)
        project.validate_project()
        from .project_check import check_display
        check_display(project)          # atomic: a file the panels cannot read is refused before anything on screen or in main changes
        dialog=getattr(self,'_parametric_dialog',None)
        if dialog is not None and dialog.worker and dialog.worker.isRunning():raise ValueError('Configuration run is active')
        previous=(self.project,self.project_path,self.dirty)
        try:
            self.component_replay_project=None
            self.project=project;self.project_path=path;self.builder.project=project;self.builder.rebuild();self.builder.update_edges();self.builder.fit()
            if hasattr(self,'drive_design'):self.drive_design.sync_from_project()
            if hasattr(self,'advanced_panel'):self.advanced_panel.sync_from_project()
            if getattr(self,'audio',None):self.audio.apply_settings(project.display)
            if hasattr(self,'components_workspace'):
                self.viewport.install_components(project);self.components_workspace.refresh()
                self.refresh_assembly_tree()
            self.refresh_explorer();self.inspect(project.graph.components[0]) if project.graph.components else None
            from marine_sat_sim.visualization.watch import normalize_camera
            self.duration.setText(str(project.duration_s));self._show_end_time()
            self.camera.blockSignals(True);self.camera.setCurrentText(normalize_camera(project.display.get('camera','FOLLOW')));self.camera.blockSignals(False)
            self.viewport.set_camera(self.camera.currentText())
            self.overlays.setChecked(project.display.get('overlays',False))
            for key,value in display_settings(project.display).items():
                self.viewport.set_option(key,value)
                if key=='quality':
                    shown='STANDARD' if value=='MEDIUM' else value
                    self.quality.blockSignals(True);self.quality.setCurrentText(shown if shown in ('LOW','STANDARD','HIGH') else 'STANDARD');self.quality.blockSignals(False)
                elif key=='visual_draft_offset_m':
                    self.draft.blockSignals(True);self.draft.setValue(value);self.draft.blockSignals(False)
                elif key in self.display_actions:
                    widget=self.display_actions[key]
                    widget.blockSignals(True);widget.setChecked(value);widget.blockSignals(False)
            self.refresh_summary();self.dirty=False;self.setWindowTitle(f'MarineSat Engineering Simulator — {project.name}');self.tabs.setCurrentIndex(1)
            old=self.analysis;self.tabs.removeTab(3);self.analysis=Analysis();self.tabs.insertTab(3,self.analysis,'Plots');old.deleteLater()
            for key in project.plot_layout:self.analysis.add_signal(key)
            self.replay=None;self.set_slider_enabled(False);self.controller.reset();self.latest_rows=[];self.last_count=-1;self.last_row=None
            self.message('INFO','Project loaded; synthetic validation status retained')
            self.viewport.last_component_row=None;self.viewport.reset_display();self.viewport.install_components(project);self.viewport.ready_preview(project)
            self._viewport_metadata_key=None
            if getattr(self,'motion',None) is not None:self.motion.after_install()
            if hasattr(self,'engineering_panel'):
                self.engineering_panel.refresh_configuration()
                from .workstation import restore_layout
                restore_layout(self)
            if dialog is not None and not getattr(self,'_restoring_project',False):
                dialog.close();dialog.deleteLater();self._parametric_dialog=None
            run_gate.clear(self);run_gate.project_warnings(self)
        except Exception:
            self._restore_project(*previous);raise
        if path:
            missing=[ref for ref in project.experiment_references if not (Path(path).parent/ref).is_file()]
            if missing:self.report_error('Project opened with missing experiment references',FileNotFoundError(', '.join(missing)),
                'Restore the referenced experiment folders. The project is open; its references have not been removed.')
    def _restore_project(self,project,path,dirty):
        if getattr(self,'_restoring_project',False):return
        self._restoring_project=True
        try:self.install_project(project,path)
        except Exception as exc:self.report_error('The open project could not be restored',exc,'Save your work under a new name and restart the application.')
        finally:self._restoring_project=False
        self.dirty=dirty;self.setWindowTitle(f'MarineSat Engineering Simulator — {project.name}'+(' *' if dirty else ''))
    def new(self):
        if self.confirm_discard():self.install_project(new_project());self.builder.auto_layout();self.mark_dirty()
    def open_example(self):
        if self.confirm_discard():self.install_project(new_project());self.builder.auto_layout();self.mark_dirty()
    def open_dialog(self):
        if not self.confirm_discard():return
        path,_=QFileDialog.getOpenFileName(self,'Open MarineSat project','',OPEN_PROJECT_FILTER)
        if path:self.safe(lambda:self.install_project(load_project(path),Path(path)))
    def save_dialog(self,save_as=False):
        dialog=getattr(self,'_parametric_dialog',None)
        if dialog is not None and dialog.authoritative:
            dialog.safe(dialog.save)
            self.message('INFO','Active configuration uses typed JSON; legacy project file was not overwritten')
            return
        self.save_legacy_project_dialog(save_as)
    def save_legacy_project_dialog(self,save_as=False):
        path=str(self.project_path) if self.project_path and not save_as else QFileDialog.getSaveFileName(self,'Save project',self.project.name+'.msatproj','MarineSat (*.msatproj)')[0]
        if path:
            try:save_project(self.project,path)
            except Exception as exc:self.report_error('Project could not be saved',exc);return False
            self.project_path=Path(path);self.dirty=False;self.setWindowTitle(f'MarineSat Engineering Simulator — {self.project.name}');self.message('INFO','Project saved')
            return True
        return False
    def pause(self):
        if self.replay is not None:self.replay.playing=False
        elif self.controller.state=='RUNNING':
            self.controller.pause()
            if self.session.state=='RUNNING':
                self.session.pause()
            self._apply_audio(self.last_row, True)
        self._sync_visual_status()
    def resume(self):
        if self.replay is not None:self.replay.playing=True
        elif self.controller.state=='PAUSED':
            if self.session.state=='PAUSED':self.session.resume()
            self.controller.resume()
        self._sync_visual_status()
    def stop(self):
        if self.replay is not None:self.replay.playing=False;self.replay.seek(0);self.replay_accumulator=0
        else:
            if self.controller.state in self.controller.ACTIVE:self.controller.stop()
            self._release_visualizer()
        self._apply_audio(None, True)
        self._sync_visual_status()
    def reset(self):
        self.require_idle()
        run_gate.finish(self)
        self._display_failed=False
        self._release_visualizer()
        self.controller.reset();self.replay=None;self.set_slider_enabled(False);self.latest_rows=[];self.last_count=-1;self.last_row=None
        self._viewport_metadata_key=None
        if getattr(self,'motion',None) is not None:self.motion.loop.reset()
        self.component_replay_project=None;self.last_state='';self.event_cursor=0
        self.analysis.clear();self.analysis.clear_time=-1;self.data_model.set_rows([]);self.set_locked(False);self._status_pending=None;self.clock.setText(' t 0.000 s · READY')
        self.viewport.reset_display()
        self.viewport.last_component_row=None;self.viewport.install_components(self.project);self.viewport.ready_preview(self.project)
        if hasattr(self,'engineering_panel'):self.engineering_panel.present([],'READY',0)
        self.components_workspace.refresh()
        self.refresh_summary();run_gate.clear(self)
        self.timer.start()
    def clear_run_display(self):
        """A Component Library run starts: its samples live in the library window, so the samples of an older run leave the plots, the table and the HUD. Otherwise they
        would stand under this run's result (gui/run_gate.library_started)."""
        self.controller.reset();self.latest_rows=[];self.last_count=-1;self.last_row=None;self._viewport_metadata_key=None;self._status_pending=None;self.event_cursor=0
        self.analysis.clear();self.analysis.clear_time=-1;self.data_model.set_rows([])
        self.viewport.reset_display();self.viewport.last_component_row=None;self.viewport.install_components(self.project);self.viewport.ready_preview(self.project)
        if hasattr(self,'engineering_panel'):self.engineering_panel.present([],'READY',0)
    def set_locked(self,value):
        self.locked=value
        reason=self.busy_reason() or ('replay loaded — Reset replay before changing the configuration' if self.replay is not None else 'configuration locked')
        for widget in (self.builder,self.library,self.duration,self.inspector):self._enable(widget,not value,reason)
        inner=self.inspector.widget()
        apply=inner.findChild(QPushButton,'apply_parameters') if inner is not None else None
        if apply is not None and apply.property('editable'):self._enable(apply,not value,reason)
        if hasattr(self,'motion') and hasattr(self.motion,'conditions') and hasattr(self.motion.conditions,'set_wind_editable'):
            self.motion.conditions.set_wind_editable(not value,self.busy_reason() or 'replay loaded — reset replay before changing the wind input')
            self.motion.conditions.set_scenario_editable(not value,reason)
        if hasattr(self,'integrated_catalog'):
            self.integrated_catalog.sync_controls()        # central workflow state decides each control, with reasons
        if hasattr(self,'drive_design'):self.drive_design.set_editable(not value,reason)
        if hasattr(self,'advanced_panel'):self.advanced_panel.set_editable(not value,reason)
    def replay_dialog(self):
        if self.controller.state in self.controller.ACTIVE:self.message('WARNING','Stop simulation before replay');return
        path,_=QFileDialog.getOpenFileName(self,'Replay results',str(ROOT/'outputs/hydrodynamic_seakeeping_demo/results.csv'),'CSV (*.csv)')
        if path:self.safe(lambda:self.load_replay(path))
    def load_replay(self,path):
        self.require_idle()
        try:candidate=Replay.load(path)
        except (OSError,KeyError,TypeError,ValueError) as exc:     # text file, foreign CSV, damaged metadata: the reason, with the file's name
            raise ValueError(f'{Path(path).name} cannot be replayed: {str(exc).splitlines()[0] if str(exc) else type(exc).__name__}. A replay needs the results.csv of a run.') from exc
        self._replay_visual_override=None
        if candidate.metadata.get('next8_configuration'):
            from marine_sat_sim.parametric.models import SimulationConfiguration
            candidate.next8_configuration=SimulationConfiguration.model_validate(candidate.metadata['next8_configuration'])
        from marine_sat_sim.application.service import validated_wave_components
        config=candidate.metadata.get('configuration',{})
        candidate.metadata['wave_components']=validated_wave_components(candidate.metadata)
        from marine_sat_sim.application.project import Project
        snapshot=candidate.metadata.get('project_snapshot')
        replay_project=Project.model_validate(snapshot) if snapshot else new_project()
        replay_project.validate_project()
        record=run_gate.read_record(path,candidate.metadata)
        problem=run_gate.record_problem(path,candidate.metadata)
        if problem and record[1] is None:self.message('WARNING',f'Run record side file unusable: {problem} · this replay is NOT RECORDED (requirement, drive and result unknown); the samples are unaffected')
        run_gate.overlay_record(replay_project,record)     # drive / requirement of this replay: its side file, else nothing
        self.replay=candidate;self.replay_folder=Path(path).parent;self.replay_accumulator=float(self.replay.times[0]);self.set_slider_enabled(True);self.replay.playing=True;self.last_count=-1;self.analysis.clear_time=-1
        self.latest_rows=self.replay.rows;self.tabs.setCurrentIndex(2);self.message('INFO',f'Replay loaded: {len(self.replay.rows)} actual saved samples')
        from marine_sat_sim.application.provenance import check_text,replay_check     # recorded software version / source hash vs this program (G-050); a warning, never a refusal
        try:provenance=replay_check(candidate.metadata,record[1])
        except Exception as exc:provenance=dict(warning=True,text=f'SOURCE NOT COMPARABLE: provenance could not be read ({type(exc).__name__})')
        self.message('WARNING' if provenance['warning'] else 'INFO',check_text(provenance))
        wave=config.get('waves',{});sat=config.get('satellite',{})
        import math
        longitude=math.degrees(sat['longitude_rad']) if 'longitude_rad' in sat else 'unknown'
        from marine_sat_sim.advanced.fingerprint import effective_identity
        self.sea_label.setText(f'REPLAY · Hs {wave.get("hs_m","unknown")} m / Tp {wave.get("tp_s","unknown")} s · GEO {longitude}° · EFFECTIVE IDENTITY {effective_identity(candidate.metadata)["status"]}')
        self.set_locked(True)
        if hasattr(self,'components_workspace'):
            from marine_sat_sim.application.project import Project
            self.component_replay_project=replay_project
            self.viewport.install_components(self.component_replay_project);self.components_workspace.refresh()
            self.refresh_assembly_tree()
            if not snapshot or not snapshot.get('engineering'):self.message('INFO','Replay component mapping: LEGACY / generic defaults, not measured hardware identity')
        run_gate.replay_loaded(self,path,candidate.metadata,record)

    def select_component(self,identity):
        from marine_sat_sim.visualization.component_identity import IDENTITIES
        role={'gearbox':'az_gearbox','pid':'controller'}.get(identity,identity)
        if role in IDENTITIES:self.project.display['selected_component_identity']=IDENTITIES[role]
        self.viewport.select_component(identity)
        scene=self.builder.scene();scene.blockSignals(True)
        scene.clearSelection()
        if identity in self.builder.nodes:self.builder.nodes[identity].setSelected(True)
        scene.blockSignals(False)
        component=next((c for c in self.project.graph.components if c.id==identity),None)
        if component:self.inspect(component)
        if hasattr(self,'assembly_items') and identity in self.assembly_items:
            self.assembly_tree.setCurrentItem(self.assembly_items[identity])
            self.assembly_tree.scrollToItem(self.assembly_items[identity])

    def refresh_assembly_tree(self):
        if not hasattr(self,'assembly_tree'):return
        from marine_sat_sim.components.catalog import assembly_for
        a=assembly_for(self.components_workspace.current_project());self.assembly_tree.clear();self.assembly_items={}
        def item(key):
            if key in self.assembly_items:return self.assembly_items[key]
            instance=a.instances[key];parent=item(instance.parent_instance_id) if instance.parent_instance_id else self.assembly_tree
            label=next((c.label for c in self.project.graph.components if c.id==key),key)
            definition=a.definitions[instance.definition_id]
            entry=QTreeWidgetItem(parent,[label+' · '+definition.name.replace('GENERIC / SYNTHETIC — ','').replace('USER-DEFINED — ','')]);entry.setData(0,Qt.ItemDataRole.UserRole,key)
            kind=next((c.type for c in self.project.graph.components if c.id==key),None)
            entry.setIcon(0,icon('Drives' if kind in ('az_motor','el_motor','gearbox') else 'Sensors',kind))
            entry.setToolTip(0,a.definitions[instance.definition_id].name+'\n'+instance.definition_id)
            self.assembly_items[key]=entry;return entry
        for key in a.instances:item(key)
        self.assembly_tree.expandAll()

    def show_component_layout(self):
        self.tabs.setCurrentIndex(2);self.left_tabs.setCurrentWidget(self.assembly_tree)
        self.camera.setCurrentText('ANTENNA');self.select_component('az_motor')
        self.show_bottom_panel(self.catalog_dock)
        for dock in self.findChildren(QDockWidget):
            if dock.windowTitle() in ('SIGNAL BROWSER','MESSAGES / EVENTS','REPLAY TIMELINE — exact saved samples'):dock.hide()

    def show_bottom_panel(self,dock):
        """Bottom-panel rule (replaces the former visibilityChanged cross-hide): the catalog and the
        engineering/drive-design tab set are exclusive; raising a tabified dock never hides its siblings."""
        engineering=getattr(self,'engineering_dock',None)
        responsive=getattr(self,'responsive',None)
        if responsive is not None:responsive.expand()     # an operator request always shows the panel content
        if dock is self.catalog_dock:
            if engineering is not None and not self.tabifiedDockWidgets(dock):engineering.hide()
        elif engineering is not None and not self.tabifiedDockWidgets(self.catalog_dock):self.catalog_dock.hide()
        dock.show();dock.raise_()
    def select_installation_slot(self,identity):
        dialog=self.components_workspace.installation_dialog
        if dialog and dialog.isVisible():dialog.select_slot(identity)
    def seek_replay(self,value):
        if self.replay:
            self.replay_accumulator=self.replay.times[0]+value/10000*(self.replay.times[-1]-self.replay.times[0]);self.replay.seek(self.replay_accumulator);self.last_count=-1
    def compare_stored_runs(self):
        # ADVANCED-aware wrapper (advanced/run_record, red team D3): adds model mode / estimator / ε / controller /
        # ADVANCED fingerprint to the core comparison; the legacy fingerprint is labelled PROJECT-ONLY.
        from marine_sat_sim.advanced.run_record import compare_stored_runs, comparison_text
        first=QFileDialog.getExistingDirectory(self,'Baseline run folder')
        if not first:return
        second=QFileDialog.getExistingDirectory(self,'Candidate run folder')
        if not second:return
        for folder in (first,second):
            if not (Path(folder)/'results.csv').is_file():raise ValueError(f'{Path(folder).name} is not a run folder: results.csv is missing')
        diff=compare_stored_runs(first, second)
        from .run_gate import estimator_header
        QMessageBox.information(self,f"Stored run comparison · EFFECTIVE IDENTITY {diff['effective_identity']['verdict']}",estimator_header(first,second)+comparison_text(diff))
    def export_engineering_report(self):
        # core report.md; ADVANCED records get an appended ADVANCED identity section (HISTORICAL: byte-identical core report)
        from marine_sat_sim.advanced.run_record import write_run_report
        folder=self.shown_run_folder()
        if folder is None or not (Path(folder)/'results.csv').is_file():
            chosen=QFileDialog.getExistingDirectory(self,'Stored run folder')
            if not chosen:return
            folder=Path(chosen)
        path=write_run_report(Path(folder))
        run_gate.append_estimator_aid(Path(folder),path)
        self.message('INFO','Engineering report written from stored results: '+str(path))
        record=run_gate.write_result_report(Path(folder))
        if record is not None:self.message('INFO','Requirement and run result (manifest) written beside the side file: '+str(record))
    def shown_run_folder(self):
        """Folder of the run on screen: a loaded replay's, else a Component Library run's, else the last run of the controller."""
        if self.replay is not None:return getattr(self,'replay_folder',None)
        run=getattr(self,'active_run',None)
        if getattr(run,'library',False):
            return (run_gate.run_record(self).get('run') or {}).get('run_folder') if run_gate.run_record(self) else None
        return self.controller.run_folder
    def export(self,kind):
        if getattr(getattr(self,'active_run',None),'library',False):
            raise ValueError('Export: the run on screen is a Component Library run and the data bus holds an older run. Use Export last CSV in the Component Library window.')
        rows=self.replay.rows if self.replay else self.controller.bus.all_rows();metadata=self.replay.metadata if self.replay else self.controller.metadata
        if not rows:self.message('WARNING','No engineering data available');return
        path,_=QFileDialog.getSaveFileName(self,'Export engineering data','results.'+kind,kind.upper()+f' (*.{kind})')
        if path:
            if not Path(path).parent.is_dir():raise ValueError(f'Export: the folder {Path(path).parent} does not exist')
            stated=dict(metadata or {},**run_gate.export_record(self))    # outside the try: a failure below is always the writer's
            target=Path(path);sidecar=target.with_name(target.stem+'.metadata.json')
            held=held_run(sidecar)                     # read before anything is written: a lock taken later does not turn it into UNKNOWN
            for file in ((target,sidecar) if kind=='csv' else (target,)):
                if not file.is_file():continue
                try:
                    with file.open('r+b'):pass
                except OSError as exc:
                    self.report_error('Export not started',exc,f'{file.name} cannot be written, so nothing was written: {target.name} and {sidecar.name} stay as they were. Close the application that holds it, or choose another name.');return
            try:place(export_csv if kind=='csv' else export_mat,target,sidecar if kind=='csv' else None,rows,stated);self.message('INFO',f'{kind.upper()} export completed')
            except NotPlaced as exc:
                cause=exc.cause if isinstance(exc.cause,Exception) else ValueError(str(exc.cause))
                action=MainWindow.split_export_text(target,sidecar,stated,held) if exc.written else None
                kept=f'{target.name} and {sidecar.name} stay as they were' if kind=='csv' else f'{target.name} stays as it was'
                self.report_error('Export could not be written completely' if action else 'Export could not be written',cause,action or f'{exc.file.name} stopped the export. {kept}{f" (RUN {held})" if held else ""}: RUN {stated.get("run_id") or stated.get("manifest_id")} was not written, nothing was replaced.')
    @staticmethod
    def split_export_text(target,sidecar,stated,held=None):
        """The CSV was written and its sidecar was not, so the temporary CSV was dropped. What stood beside it says what the pair would have been. None = the same run."""
        ours=stated.get('run_id') or stated.get('manifest_id')
        if not sidecar.is_file():
            return (f'{target}: the CSV was written, {sidecar.name} was not: an ORPHAN FILE WITHOUT PROVENANCE SIDECAR. It was not put in place, nothing at the target changed: '
                    'repeat the export after fixing the cause.')
        if ours is not None and ours==held:return None
        return (f'{target.name} of RUN {ours or "UNKNOWN"} would stand beside {sidecar.name} of RUN {held or "UNKNOWN"}: RUN ID MISMATCH. It was not put in place, the old pair stays: '
                'repeat the export after fixing the cause.')
    def add_signal(self,item,col):
        key=item.data(0,Qt.ItemDataRole.UserRole)
        if key:self.analysis.add_signal(key);self.project.plot_layout.append(key);self.mark_dirty();self.tabs.setCurrentIndex(3)
    def add_column(self):
        key=self.channel_combo.currentText()
        if key and key not in self.data_model.columns:self.data_model.set_rows(self.latest_rows,self.data_model.columns+[key])
    def refresh_signals(self,row):
        if list(row)==self.signal_keys:return
        self.signal_keys=list(row);self.signals.setUpdatesEnabled(False);self.signals.clear();self.channel_combo.clear();self.channel_combo.addItems(list(row));groups={}
        for key in row:
            group=group_for(key)
            if group not in groups:groups[group]=QTreeWidgetItem(self.signals,[group.replace('_',' ').title()])
            item=QTreeWidgetItem(groups[group],[f'{key} [{unit_for(key)}]']);item.setData(0,Qt.ItemDataRole.UserRole,key)
        self.signals.setUpdatesEnabled(True)
    def refresh_validation(self):
        from marine_sat_sim.application.validation_status import current_validation_text
        evidence=validation_evidence(ROOT/'outputs/hydrodynamic_seakeeping_demo/acceptance.json')
        report=evidence.get('evidence',{});tests=report.get('tests',{});gates=report.get('gates',{})
        classification=[
            STATUS,
            'Vessel / Antenna / Motors / Sensors: synthetic fixtures',
            'Rendered vessel: original generic illustration, not the hydrodynamic dataset hull',
            'RF: NOT IMPLEMENTED',
        ]
        historical=[
            'RETAINED HYDRODYNAMIC EVIDENCE — MILESTONE 0.3',
            'Saved baseline evidence is not certification of edited projects.',
            f'Evidence available: {"YES" if evidence.get("available") else "NO"}',
            f'Software checks: {"PASSED" if report.get("passed") else "NOT CONFIRMED"}',
            f'Baseline tests (historical): {tests.get("tests","—")}   /   Failures: {tests.get("failures","—")}   /   Skipped: {tests.get("skipped","—")}',
            f'Historical acceptance gates: {sum(bool(v) for v in gates.values())} / {len(gates)} passed (milestone 0.3 only)',
            '',
            'NUMERICAL CHECKS (historical 0.3)']
        for key in ('frequency_time_validation','spectral_time_validation','convergence','old_outputs_preserved','finite_results','three_sea_states','provenance'):
            passed=gates.get(key,gates.get(key+'.json',False))
            historical.append(f'{"PASS" if passed else "NOT CONFIRMED"}    {key.replace("_"," ").title()}')
        historical.extend(['','SCIENTIFIC LIMITS','Synthetic oscillator coefficients; no measured hull/antenna calibration.',
            'Detailed meshes, foam and water reflections do not establish physical validity.',
            'No RF, LEO, BEM, MPC or HIL model is added by the visual milestone.','',
            'TRACEABLE RECORDS','outputs/hydrodynamic_seakeeping_demo/acceptance.json',
            'outputs/gui_milestone_0_4_1/acceptance.json — historical visual software evidence',
            'outputs/next6_2_visual_correction/regression.json — preferred current regression artifact'])
        self.validation.setPlainText('VALIDATION & PROVENANCE\n\n'+current_validation_text(
            root=ROOT,historical_lines=historical,classification_lines=classification))
    def tick(self):
        start=time.perf_counter();wall_dt=start-self.last_wall;self.last_wall=start;self.tick_intervals.append(wall_dt);self.tick_intervals=self.tick_intervals[-1800:]
        if self.replay:
            speed=10. if self.speed.currentText()=='MAX' else float(self.speed.currentText()[:-1])
            if self.replay.playing:
                self.replay_accumulator+=wall_dt*speed;self.replay.seek(self.replay_accumulator)
                if self.replay.position==len(self.replay.rows)-1:self.replay.playing=False
            count=self.replay.position+1;rows=self.replay.rows[:count:max(1,count//1800)]
            if not rows or rows[-1] is not self.replay.rows[self.replay.position]:rows=rows+[self.replay.rows[self.replay.position]]
            metadata=self.replay.metadata;state='REPLAY · '+('PLAYING' if self.replay.playing else 'PAUSED')
            self.slider.setValue(round((self.replay.times[self.replay.position]-self.replay.times[0])/max(1e-12,self.replay.times[-1]-self.replay.times[0])*10000))
        else:
            rows,count=self.controller.bus.view();metadata=self.controller.metadata or {};state=self.controller.state
            events=list(self.controller.bus.events)
            for level,message in events[self.event_cursor:]:self.message(level,message)
            self.event_cursor=len(events)
            run_gate.finish(self)
        if getattr(self,'audio',None):
            self.audio.lifecycle(('REPLAY_PLAYING' if self.replay.playing else 'REPLAY_PAUSED') if self.replay else state)
        if state!=self.last_state:
            self.last_state=state;self.statusBar().showMessage(self.project.name+' | Configuration: installed | '+self.sea_label.text()+' | '+state+' | SYNTHETIC DATA · PHYSICAL VALIDATION PENDING')
            self.viewport.lifecycle_state(state,self.last_row)
            if state=='ERROR':
                self.report_error('Simulation failed',RuntimeError(self.controller.error or 'Worker failed'),
                    'Partial results, if available, remain in the run folder. Use Reset, correct the configuration or output path, then Run again.')
            if state in ('ERROR','STOPPED','COMPLETED') and self.session.backend=='ENGINEERING':
                self.session.stop()
        active=self.controller.state in self.controller.ACTIVE
        visual_busy=self.session.state in ('PREPARING','STARTING_VISUALIZER','CONNECTING','STOPPING')
        self.update_controls()
        if hasattr(self,'engineering_panel'):self.engineering_panel.present(rows,state,count)
        if self.session.state in ('RUNNING','PAUSED') and self.session.backend=='HIGH_FIDELITY_UNREAL':
            if start-getattr(self,'_last_window_check',0)>2:
                self._last_window_check=start
                try:
                    from marine_sat_sim.visualization.desktop_window import windows_for_pid
                    from marine_sat_sim.visualization.runtime_transport import runtime_status
                    from marine_sat_sim.visualization.runtime_startup import scene_is_ready
                    status=runtime_status(self.unreal_bridge._sock)
                    self._visual_runtime_status=status
                    windows=windows_for_pid(self._owned_visualizer.pid) if self._owned_visualizer else []
                    self._desktop_visual_ready=bool(scene_is_ready(status) and
                        any(w['visible'] and not w['minimized'] and w['width']>=320 and w['height']>=200 for w in windows))
                    if not self._desktop_visual_ready:self.session.last_error='Connected but desktop scene/window unavailable; use Show Unreal window'
                except Exception as exc:
                    self._desktop_visual_ready=False;self.session.last_error=str(exc)
                self._sync_visual_status()
            if self._owned_visualizer is not None and self._owned_visualizer.owned and not self._owned_visualizer.alive():
                self.session.note_disconnect();self.message('ERROR','Visualization disconnected. Scientific results are unchanged.')
                self._sync_visual_status()
        if count!=self.last_count and rows:
            self.last_count=count;row=rows[-1];self.last_row=row;self.refresh_signals(row)
            self.send_unreal_state()
            self._apply_audio(row, self.controller.state=='PAUSED' or (self.replay is not None and not self.replay.playing))
            components=metadata.get('wave_components')
            if components is None and metadata.get('configuration',{}).get('waves'):
                # Reconstruct via application API helper, not a widget wave equation.
                from marine_sat_sim.application.service import replay_wave_components
                components=replay_wave_components(metadata);metadata['wave_components']=components
            if self.tabs.currentIndex()==2:
                # metadata() rebuilds labels/links: only when the run metadata or lifecycle changes.
                key=(id(metadata),state)
                if key!=getattr(self,'_viewport_metadata_key',None):
                    self._viewport_metadata_key=key;self.viewport.metadata(metadata,state)
                motion=getattr(self,'motion',None)
                if motion is not None and getattr(self,'smooth_playback',False):
                    motion.loop.components=components  # render loop presents interpolated VISUAL POSES
                else:
                    self.viewport.present(row,components)
            # Engineering plots refresh at <= 10 Hz: redrawing ~15 curves on every 33 ms tick competed with the
            # render loop on the UI thread (red-team I7: 25-45 FPS in the ANALYSIS workspace). Display only.
            if self.tabs.currentIndex()==3 and (start-getattr(self,'_last_plot_draw',-1.)>=.1 or state in ('COMPLETED','STOPPED','ERROR')):
                self._last_plot_draw=start;self.analysis.present(rows)
            end=self.replay.times[-1] if self.replay else self.project.duration_s
            dt=self.replay.times[1]-self.replay.times[0] if self.replay and len(self.replay.times)>1 else self.project.dt_s
            # Clock + status line at <= 1/STATUS_MIN_INTERVAL_S Hz (immediately on a lifecycle change); the newest
            # sample is kept pending so the final time is always shown (flushed below even without new rows).
            self._status_pending=(row['time_s'],end,dt)
            self._flush_status(start,state)
            # Full-model reset of the raw data table (10-30 k rows, stretched header) only while the Telemetry tab is
            # shown or once at a terminal state; export/replay paths read the bus directly and are not affected.
            terminal_key=(state,id(self.replay),len(self.controller.bus.all_rows()) if self.replay is None else len(self.replay.rows)) if state in ('COMPLETED','STOPPED','ERROR') else None
            if (self.tabs.currentIndex()==4 and start-self.last_table>.5) or (terminal_key is not None and terminal_key!=getattr(self,'_table_terminal_key',None)):
                self._table_terminal_key=terminal_key
                self.latest_rows=self.replay.rows if self.replay else self.controller.bus.all_rows()
                columns=self.data_model.columns or ['time_s','vessel_roll_rad','vessel_pitch_rad','vessel_heave_m','az_motor_current_A','el_motor_current_A','pointing_error_deg']
                self.data_model.set_rows(self.latest_rows,columns);self.last_table=start
                if self.replay is not None and self.tabs.currentIndex()==4:
                    self.data_table.selectRow(self.replay.position)
                    self.data_table.scrollTo(self.data_model.index(self.replay.position,0))
        if getattr(self,'_status_pending',None) is not None:self._flush_status(start,state)
        self.frame_costs.append(time.perf_counter()-start);self.frame_costs=self.frame_costs[-1800:]
    STATUS_MIN_INTERVAL_S=.2   # presentation-only: clock / status text refresh cadence during runs (<= 5 Hz)
    def _flush_status(self,now,state):
        pending=getattr(self,'_status_pending',None)
        if pending is None:return
        if state==getattr(self,'_status_state',None) and now-getattr(self,'_status_wall',-1e9)<self.STATUS_MIN_INTERVAL_S:return
        t,end,dt=pending;self._status_pending=None;self._status_state=state;self._status_wall=now
        clock=f'  t {t:.3f} / {end:g} s   dt {dt:g} s'
        if self.clock.text()!=clock:self.clock.setText(clock)
        self.statusBar().showMessage(f'{self.project.name[:42]}  |  {state}  |  t {t:.3f} s  |  Fixed-step RK4 / {dt:g} s  |  SYNTHETIC · VALIDATION PENDING')
    VIEWPORT_MIN_HEIGHT=300
    def resizeEvent(self,event):
        super().resizeEvent(event)
        # Window resize only (operator panel drags are not resize events of the window): when a smaller
        # window would leave the 3D workspace below VIEWPORT_MIN_HEIGHT, the bottom panels give up height
        # down to their own minimum, then the low-resolution levels of gui/responsive.py apply (measured,
        # with hysteresis). Deferred so the dock layout has settled first.
        if getattr(self,'_viewport_guard_pending',False):return
        self._viewport_guard_pending=True
        QTimer.singleShot(0,self._protect_viewport_height)
    def _protect_viewport_height(self):
        self._viewport_guard_pending=False
        try:
            responsive=getattr(self,'responsive',None)
            if responsive is not None:responsive.schedule('resize');return
            from .responsive import shrink_bottom_panels
            shrink_bottom_panels(self,self.VIEWPORT_MIN_HEIGHT)      # during construction: the former rule only
        except Exception:
            pass   # presentation convenience only; never interrupt a resize
    def closeEvent(self,event):
        if not getattr(self,'_closing_requested',False):
            if not self.confirm_close_run():
                event.ignore();return
            if not self.confirm_discard(allow_active=True):
                event.ignore();return
            if not self.confirm_close_compare():
                event.ignore();return
            self._closing_requested=True
        if getattr(self,'installation',None):self.installation.cancel()
        startup=getattr(self,'_runtime_startup',None)
        if startup is not None and not startup.done.is_set():
            startup.cancel()
        dialog=getattr(self,'_parametric_dialog',None)
        if dialog and dialog.worker and dialog.worker.isRunning():
            self._closing_requested=False
            self.message('INFO','Wait for the configuration run to finish before closing');event.ignore();return
        if self.session.state in ('RUNNING','PAUSED','CONNECTING','STARTING_VISUALIZER','PREPARING'):
            self._release_visualizer()
        self.unreal_bridge.close()
        job=self.components_workspace.comparison_job
        if job and job.active:
            job.cancel()
        if self.experiments.active:
            self.experiments.cancel(True)
        if self.drive_design_busy():
            cancel=getattr(self.drive_design,'cancel',None)
            if callable(cancel):
                try:cancel()
                except Exception as exc:self.message('WARNING','Drive design comparison could not be cancelled: '+str(exc))
        if self.controller.thread is not None and self.controller.thread.is_alive():
            self.controller.stop()
        if self.busy_reason():
            self.statusBar().showMessage('Closing — waiting: '+self.busy_reason())
            self.setEnabled(False);QTimer.singleShot(200,self.close);event.ignore();return
        run_gate.finish(self)
        self.timer.stop();self.experiments.timer.stop();self.components_workspace.comparison_timer.stop()
        if getattr(self,'audio',None):self.audio.shutdown()
        self.viewport.setSource(QUrl());event.accept()


def main():
    import multiprocessing
    multiprocessing.freeze_support()
    parser=argparse.ArgumentParser();parser.add_argument('--project');parser.add_argument('--replay');args=parser.parse_args()
    app=QApplication.instance() or QApplication(sys.argv[:1]);app.setApplicationName('MarineSat Engineering Simulator')
    window=MainWindow()
    def exception_hook(kind,error,tb):
        window.report_error('Unexpected application error',error.with_traceback(tb))
    sys.excepthook=exception_hook
    if args.project:window.safe(lambda:window.install_project(load_project(args.project),Path(args.project)))
    if args.replay:window.safe(lambda:window.load_replay(args.replay))
    window.show();return app.exec()


if __name__=='__main__':raise SystemExit(main())
