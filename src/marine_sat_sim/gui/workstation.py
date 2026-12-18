"""Presentation-only workspace composition over the existing application widgets."""
import math
import time
from PySide6.QtCore import Qt,QRect,QSize,QByteArray
from PySide6.QtWidgets import (QWidget,QLayout,QWidgetItem,QLabel,QVBoxLayout,QHBoxLayout,
    QPushButton,QTabWidget,QDockWidget,QToolBar,QScrollArea,QFrame)
import pyqtgraph as pg


class FlowLayout(QLayout):
    """Keep controls at their usable size and wrap at logical DPI-independent widths."""
    def __init__(self,parent=None):
        super().__init__(parent);self.items=[];self.setContentsMargins(0,0,0,0);self.setSpacing(5)
    def addItem(self,item):self.items.append(item)
    def count(self):return len(self.items)
    def itemAt(self,index):return self.items[index] if 0<=index<len(self.items) else None
    def takeAt(self,index):return self.items.pop(index) if 0<=index<len(self.items) else None
    def insertWidget(self,index,widget):self.addChildWidget(widget);self.items.insert(index,QWidgetItem(widget))
    def addStretch(self,*args):pass
    def expandingDirections(self):return Qt.Orientation(0)
    def hasHeightForWidth(self):return True
    def heightForWidth(self,width):return self.arrange(QRect(0,0,width,0),False)
    def sizeHint(self):return self.minimumSize()
    def minimumSize(self):
        size=QSize()
        for item in self.items:
            if not item.isEmpty():size=size.expandedTo(item.minimumSize())
        return size
    def setGeometry(self,rect):super().setGeometry(rect);self.arrange(rect,True)
    def arrange(self,rect,apply):
        x=rect.x();y=rect.y();height=0
        for item in self.items:
            if item.isEmpty():continue
            size=item.sizeHint();width=min(size.width(),rect.width())
            if x>rect.x() and x+width>rect.right()+1:x=rect.x();y+=height+self.spacing();height=0
            if apply:item.setGeometry(QRect(x,y,width,size.height()))
            x+=width+self.spacing();height=max(height,size.height())
        return y+height-rect.y()


def button(text,callback,layout):
    widget=QPushButton(text);widget.clicked.connect(callback);layout.addWidget(widget);return widget


class EngineeringPanel(QWidget):
    """Read-only views of existing telemetry and routes to existing tools."""
    def __init__(self,main):
        super().__init__();self.main=main;self.last_update=0.;self.last_configuration=None
        layout=QVBoxLayout(self);layout.setContentsMargins(6,2,6,4)
        self.tabs=QTabWidget();self.tabs.setDocumentMode(True);layout.addWidget(self.tabs)
        telemetry=QWidget();tl=QVBoxLayout(telemetry);tl.setContentsMargins(6,4,6,2)
        bar=QHBoxLayout();tl.addLayout(bar);self.values={}
        for key,title in [('time_s','TIME · s'),('pointing_error_deg','POINTING ERROR · °'),
            ('antenna_azimuth_rad','AZ ACTUAL · °'),('antenna_elevation_rad','EL ACTUAL · °'),
            ('vessel_roll_rad','ROLL · °'),('vessel_pitch_rad','PITCH · °')]:
            cell=QWidget();col=QVBoxLayout(cell);col.setContentsMargins(4,0,4,0)
            label=QLabel(title);label.setObjectName('metricCaption');col.addWidget(label)
            value=QLabel('—');value.setObjectName('metricValue');col.addWidget(value)
            bar.addWidget(cell,1);self.values[key]=value
        actions=FlowLayout();tl.addLayout(actions)
        button('Full telemetry',lambda:main.tabs.setCurrentIndex(4),actions)
        button('Replay saved run',lambda:main.safe(main.replay_dialog),actions)
        button('Export CSV',lambda:main.safe(lambda:main.export('csv')),actions)
        self.sample_note=QLabel('READY · no scientific samples yet');tl.addWidget(self.sample_note)
        self.tabs.addTab(telemetry,'Telemetry')
        plots=QWidget();pl=QVBoxLayout(plots);pl.setContentsMargins(2,0,2,0)
        self.canvas=pg.GraphicsLayoutWidget();self.canvas.setBackground('#111d2b');self.canvas.setMinimumHeight(120);pl.addWidget(self.canvas)
        self.plot_curves=[]
        for column,(title,key,unit) in enumerate([('Pointing error','pointing_error_deg','deg'),('AZ actual','antenna_azimuth_rad','deg')]):
            plot=self.canvas.addPlot(row=0,col=column,title=title);plot.setLabel('left',unit);plot.setLabel('bottom','Time',units='s')
            plot.showGrid(x=True,y=True,alpha=.15);self.plot_curves.append((plot.plot(pen=pg.mkPen('#70c2d4',width=1.5)),key))
        self.tabs.addTab(plots,'Live plots')
        experiment=QWidget();el=QVBoxLayout(experiment);el.setContentsMargins(6,4,6,4)
        self.configuration=QLabel();self.configuration.setWordWrap(True);el.addWidget(self.configuration)
        eb=FlowLayout();el.addLayout(eb)
        button('Experiment Manager',lambda:main.tabs.setCurrentWidget(main.experiments),eb)
        button('New experiment',lambda:main.experiments.safe(main.experiments.new),eb)
        button('Component experiment',main.show_component_layout,eb)
        self.tabs.addTab(experiment,'Experiments')
        compare=QWidget();cl=QVBoxLayout(compare);cl.setContentsMargins(6,4,6,4)
        note=QLabel('Compare frozen configurations and recorded numerical results. Replay and exports use saved samples; no new simulation.');note.setWordWrap(True);cl.addWidget(note)
        cb=FlowLayout();cl.addLayout(cb)
        button('Compare stored runs',lambda:main.safe(main.compare_stored_runs),cb)
        button('Experiment comparison',lambda:(main.tabs.setCurrentWidget(main.experiments),main.experiments.tabs.setCurrentIndex(3)),cb)
        button('Engineering report',lambda:main.safe(main.export_engineering_report),cb)
        self.tabs.addTab(compare,'Compare')
        self.tabs.addTab(main.console,'Events / Log');main.console.setMaximumHeight(16777215)
        self.refresh_configuration()
    def refresh_configuration(self):
        from marine_sat_sim.components.catalog import assembly_for
        p=self.main.component_replay_project or self.main.project;a=assembly_for(p)
        text='CURRENT CONFIGURATION  ·  '+p.name+'\n'+'   |   '.join(
            role.replace('_',' ').upper()+': '+a.definitions[a.instances[role].definition_id].name
            for role in ('az_motor','el_motor','gearbox','encoder') if role in a.instances)
        if text!=self.last_configuration:self.configuration.setText(text);self.last_configuration=text
    def present(self,rows,state,count):
        now=time.monotonic()
        if now-self.last_update<.12:return
        self.last_update=now
        row=rows[-1] if rows else {}
        for key,label in self.values.items():
            value=row.get(key)
            if value is not None and key.endswith('_rad'):value=math.degrees(value)
            label.setText('—' if value is None else f'{value:.3f}')
        self.sample_note.setText(f'{state} · {count:,} recorded samples · display only; raw export is full resolution')
        if self.tabs.currentIndex()==1:
            for curve,key in self.plot_curves:
                curve.setData([r['time_s'] for r in rows],[math.degrees(r[key]) if key.endswith('_rad') else r[key] for r in rows])


def configure(main):
    available=main.screen().availableGeometry()
    main.resize(min(main.width(),available.width()-16),min(main.height(),available.height()-30))
    main.tabs.setDocumentMode(True)
    for index,label in enumerate(('Start','2D Model','3D Workspace','Plots','Telemetry','Validation','Experiments','Components','Configuration')):
        main.tabs.setTabText(index,label)
    main.tabs.tabBar().setExpanding(False)
    main.tree_dock.setWindowTitle('SYSTEM / ASSEMBLY');main.inspector_dock.setWindowTitle('COMPONENT INSPECTOR')
    main.left_tabs.setMinimumWidth(150);main.inspector.setMinimumWidth(200)     # no maximum: the separators are free to drag
    main.assembly_tree.setIndentation(13)
    for dock in main.findChildren(QDockWidget):
        if not dock.objectName():dock.setObjectName('dock_'+dock.windowTitle().replace(' ','_'))
    for index,toolbar in enumerate(main.findChildren(QToolBar)):
        if not toolbar.objectName():toolbar.setObjectName('toolbar_'+str(index))
    main.engineering_panel=EngineeringPanel(main)
    # G-006: scrolls like the DRIVE DESIGN panel. Tabified with it, the panel's own minimum (~190 px: metrics, buttons,
    # plot canvas) was the floor of the whole bottom area, so DRIVE DESIGN could not give the 3D view height at 1100x650.
    scroll=QScrollArea();scroll.setObjectName('engineeringResultsScroll');scroll.setWidgetResizable(True)
    scroll.setFrameShape(QFrame.Shape.NoFrame);scroll.setWidget(main.engineering_panel);scroll.setMinimumHeight(60)
    main.engineering_dock=main.dock('ENGINEERING / RESULTS',scroll,Qt.DockWidgetArea.BottomDockWidgetArea)
    main.engineering_dock.setObjectName('engineeringResultsDock')
    main.engineering_dock.setMinimumHeight(86)
    if hasattr(main,'drive_dock'):            # DRIVE DESIGN shares the bottom area as a tab next to ENGINEERING / RESULTS
        main.tabifyDockWidget(main.engineering_dock,main.drive_dock);main.engineering_dock.raise_()
        main.view_menu.addAction('Open DRIVE DESIGN panel',lambda:_show_panel(main,main.drive_dock))
    # Exclusive bottom panels are decided by page / workspace rules (page_changed, WorkspaceManager._built_in_pages),
    # not by visibilityChanged cross-hiding, which also fires on tab-raise and trapped tabified docks.
    main.components_workspace.view_changed.connect(main.engineering_panel.refresh_configuration)
    main.tabs.currentChanged.connect(lambda index:page_changed(main,index))
    main.view_menu.addSeparator()
    main.view_menu.addAction('Reset engineering layout (default panels; forgets the layout saved in the project)',lambda:reset_layout(main,True))
    main.view_menu.addAction('Save workspace layout in project',lambda:save_layout(main))
    main.view_menu.addAction('Restore saved workspace layout',lambda:restore_layout(main))
    main.view_menu.addAction('Show telemetry / plots',lambda:_show_panel(main,main.engineering_dock))
    main.view_menu.addAction('Open component browser',lambda:_show_panel(main,main.catalog_dock))


def _show_panel(main,dock):
    show=getattr(main,'show_bottom_panel',None)
    if callable(show):show(dock)
    else:dock.show();dock.raise_()


def page_changed(main,index):
    # Focus full-page analysis/configuration without destroying dock state or widgets. These are program-driven
    # hides: the workspace layout memory must not record them (WorkspaceManager.capture_allowed + _applying guard).
    manager=getattr(main,'workspaces',None);previous=getattr(manager,'_applying',False) if manager is not None else False
    if manager is not None:manager._applying=True
    try:
        if index not in (1,2):
            main.catalog_dock.hide();main.engineering_dock.hide();main.tree_dock.hide();main.inspector_dock.hide()
        else:
            main.tree_dock.show();main.inspector_dock.show()
            if not main.catalog_dock.isVisible():main.engineering_dock.show()
    finally:
        if manager is not None:manager._applying=previous


def reset_layout(main,dirty=False):
    main.catalog_dock.hide();main.engineering_dock.show();main.tree_dock.show();main.inspector_dock.show()
    main.tabs.setCurrentIndex(2);main.left_tabs.setCurrentWidget(main.assembly_tree)
    main.resizeDocks([main.tree_dock,main.inspector_dock],[220,285],Qt.Orientation.Horizontal)
    main.resizeDocks([main.engineering_dock],[180],Qt.Orientation.Vertical)
    if dirty:
        main.project.display.pop('workspace_layout',None);main.mark_dirty()
        manager=getattr(main,'workspaces',None)
        if manager is not None:manager.reset_layout()


def save_layout(main):
    responsive=getattr(main,'responsive',None)      # never the program-folded toolbar / collapsed panels (responsive.py)
    state=responsive.persistable_state() if responsive is not None else main.saveState()
    from .workspace import DOCK_STATE_VERSION
    main.project.display['workspace_layout']=f'v{DOCK_STATE_VERSION}:'+bytes(state.toBase64()).decode('ascii');main.mark_dirty()
    main.message('INFO','Workspace layout saved in project presentation settings. Save the project to retain it.')


def stored_layout_state(data):
    """Base64 dock state of a saved project layout, or None when it is missing, unversioned or from another dock layout version (then ignored)."""
    from .workspace import DOCK_STATE_VERSION
    prefix=f'v{DOCK_STATE_VERSION}:'
    return data[len(prefix):] if isinstance(data,str) and data.startswith(prefix) and len(data)>len(prefix) else None


def restore_layout(main):
    data=stored_layout_state(main.project.display.get('workspace_layout'))
    if data:main.restoreState(QByteArray.fromBase64(data.encode('ascii')))
    else:
        reset_layout(main)
        manager=getattr(main,'workspaces',None)
        if manager is not None and manager.current in manager.names():manager.apply(manager.current,quiet=True)
