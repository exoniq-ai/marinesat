"""Transactional presentation supervisor; the existing replacement service owns physics."""
import time
from PySide6.QtCore import QObject,QTimer
from PySide6.QtWidgets import QWidget,QLabel,QComboBox,QPushButton,QVBoxLayout
from .workstation import FlowLayout
from marine_sat_sim.visualization.service_sequence import ServiceSequence,DURATION,GEOMETRY
from marine_sat_sim.visualization.bench_components import component_nodes

class InstallationController(QObject):
    def __init__(self,main):
        super().__init__(main);self.main=main;self.active=False;self.sequence=None;self.commit=None
        self.timer=QTimer(self);self.timer.setInterval(33);self.timer.timeout.connect(lambda:main.safe(self.tick))
        self.panel=QWidget();layout=QVBoxLayout(self.panel);layout.setContentsMargins(0,0,0,0)
        bar=FlowLayout();layout.addLayout(bar)
        self.mode=QComboBox();self.mode.addItems(['NORMAL','SERVICE','EXPLODED']);self.mode.currentTextChanged.connect(self.change_mode);bar.addWidget(self.mode)
        main.camera.addItem('TRACKING')
        tracking=QPushButton('Target / tracking view');tracking.clicked.connect(lambda:main.camera.setCurrentText('TRACKING'));bar.addWidget(tracking)
        self.buttons={}
        for name,fn in [('Play',self.play),('Pause',self.pause),('Skip / Finish',self.finish),('Cancel / Rollback',self.cancel),('Reset view',self.reset_view)]:
            b=QPushButton(name);b.clicked.connect(lambda checked=False,f=fn:main.safe(f));bar.addWidget(b);self.buttons[name]=b
        self.status=QLabel('SERVICE VISUALIZATION · representative geometry; no contact / thread mechanics');self.status.setWordWrap(True);layout.addWidget(self.status)
        main.tabs.widget(2).layout().insertWidget(1,self.panel);self.controls()
    def controls(self):
        for name,b in self.buttons.items():
            enabled=self.active if name!='Reset view' else not self.active
            b.setEnabled(enabled)
            b.setToolTip('' if enabled else ('Disabled: no installation in progress.' if name!='Reset view' else 'Disabled: installation in progress.'))
        self.mode.setEnabled(not self.active);self.mode.setToolTip('' if not self.active else 'Disabled: installation in progress.')
        catalog=getattr(self.main,'integrated_catalog',None)
        if catalog is not None:catalog.sync_controls()
        self._sync_layout()
    def _sync_layout(self):
        # Low-resolution policy (gui/responsive.py): the folded service row returns while a service mode or an
        # installation is active.
        responsive=getattr(self.main,'responsive',None)
        if responsive is not None:responsive.sync()
    def change_mode(self,mode):
        v=self.main.viewport;v.service_mode=mode
        if mode!='NORMAL':v.set_option('radome_visible',False)
        v.refresh_service()
        if not self.active and mode!='NORMAL':self.main.camera.setCurrentText('ANTENNA')
        self._sync_layout()
    def begin(self,project,key,commit):
        self.main.require_editable()
        role=next((c.type for c in self.main.project.graph.components if c.id==key),None)
        if role not in GEOMETRY:commit();return
        v=self.main.viewport
        candidate=next(n for n in component_nodes(project,v.bridge.value['mount'],0,0) if n['instanceId']==key)
        self.original=self.main.project;self.original_path=self.main.project_path;self.original_dirty=self.main.dirty
        self.prepared=project;self.commit=commit;self.key=key
        self.sequence=ServiceSequence(role);self.active=True
        v.service_sequence=self.sequence;v.service_candidate=candidate
        self.mode.setCurrentText('SERVICE');self.change_mode('SERVICE')
        self.main.select_component(key);self.main.components_workspace.locate()
        self.main.catalog_dock.hide();self.main.engineering_dock.show()
        v.bridge.value['ocean_life_suppressed']=True          # service close-up: ocean life hidden (presentation)
        from PySide6.QtCore import Qt
        self.main.resizeDocks([self.main.engineering_dock],[170],Qt.Orientation.Vertical)   # keep the 3D view large during the animation
        self.last=time.monotonic();self.controls();self.main.update_controls();self.timer.start();self.tick()
    def tick(self):
        if not self.active:return
        now=time.monotonic();self.sequence.advance(now-self.last);self.last=now
        self.main.viewport.refresh_service()
        state=self.sequence.frame()
        audio=getattr(self.main,'audio',None)
        if audio:audio.service_frame(state,dict(role=self.sequence.role,elapsed=round(self.sequence.elapsed,4)))
        step=state['step'].replace('_',' ')
        if state['connector']['state']=='NONE' and step.startswith('CONNECTOR'):step='PREPARE · NO ELECTRICAL LEAD'
        if state['connector']['state']=='NONE' and step=='CABLE ROUTE UPDATE':step='VERIFY SEATING'
        self.status.setText(f'{self.key.upper()} · {step} · {state["progress"]:.0%} · '+state['classification'])
        if self.sequence.done:self.finish()
    def pause(self):
        if self.active:
            self.sequence.paused=True
            if getattr(self.main,'audio',None):self.main.audio.service_paused(True)
    def play(self):
        if self.active:
            self.sequence.paused=False;self.last=time.monotonic()
            if getattr(self.main,'audio',None):self.main.audio.service_paused(False)
    def clear(self,outcome='CLEARED'):
        if getattr(self.main,'audio',None):self.main.audio.service_end(outcome)
        self.timer.stop();self.active=False
        v=self.main.viewport;v.service_sequence=None;v.service_candidate=None;v.bridge.value['ocean_life_suppressed']=False
        self.main.update_controls();self.controls()
    def finish(self):
        if not self.active:return
        commit=self.commit;self.clear('COMMIT');catalog=getattr(self.main,'integrated_catalog',None)
        try:
            if self.main.project is not self.original:raise RuntimeError('Configuration changed during installation; transaction aborted')
            commit()
            self.status.setText('INSTALLED · configuration committed · READY · REPRESENTATIVE INSTALLATION GEOMETRY')
            if catalog is not None:catalog.note_outcome('INSTALLED',self.key+' · configuration committed')
        except Exception as exc:
            if self.main.project is self.prepared:
                self.main.install_project(self.original,self.original_path);self.main.dirty=self.original_dirty
            self.main.viewport.refresh_service();self.status.setText('INSTALLATION FAILED · transaction aborted')
            if catalog is not None:catalog.note_outcome('ERROR',str(exc)[:160])
            raise
        self.main.viewport.refresh_service()
    def cancel(self):
        if not self.active:return
        self.sequence.cancelled=True;self.clear('CANCELLED');self.main.viewport.refresh_service()
        self.status.setText('CANCELLED · original configuration retained · READY')
        catalog=getattr(self.main,'integrated_catalog',None)
        if catalog is not None:catalog.note_outcome('CANCELLED')
    def reset_view(self):
        self.mode.setCurrentText('NORMAL');self.main.viewport_fit()

def configure(main):main.installation=InstallationController(main)
