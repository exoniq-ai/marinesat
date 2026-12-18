"""Presentation contracts independent of GPU and scientific execution."""
import math
from types import SimpleNamespace
import pytest
from PySide6.QtCore import QRect
from PySide6.QtWidgets import QApplication,QWidget,QPushButton,QPlainTextEdit
from marine_sat_sim.gui.workstation import FlowLayout,EngineeringPanel
from marine_sat_sim.application.project import new_project
from marine_sat_sim.engineering.importer import import_project


@pytest.fixture
def app(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    return QApplication.instance() or QApplication([])


@pytest.mark.parametrize('width',[260,420,900])
def test_controls_wrap_without_overlap(app,width):
    parent=QWidget();flow=FlowLayout(parent)
    for title in ('Fit vessel','Fit antenna','Focus selected','Service view','Capture'):
        flow.addWidget(QPushButton(title))
    parent.resize(width,200);parent.show();app.processEvents()
    flow.setGeometry(QRect(0,0,width,200))
    rects=[flow.itemAt(i).geometry() for i in range(flow.count())]
    assert all(r.left()>=0 and r.right()<width for r in rects)
    assert all(not a.intersects(b) for i,a in enumerate(rects) for b in rects[i+1:])
    assert flow.heightForWidth(width)==max(r.bottom()+1 for r in rects)
    parent.close()


def test_live_panel_uses_actual_samples_without_changing_project(app):
    project=new_project();before=import_project(project).physics_identity
    main=SimpleNamespace(project=project,component_replay_project=None,console=QPlainTextEdit(),show_component_layout=lambda:None)
    panel=EngineeringPanel(main)
    row=dict(time_s=2.,pointing_error_deg=.125,antenna_azimuth_rad=math.pi/2,
        antenna_elevation_rad=math.pi/4,vessel_roll_rad=0.,vessel_pitch_rad=0.)
    panel.present([row],'PAUSED',101)
    assert panel.values['antenna_azimuth_rad'].text()=='90.000'
    assert panel.values['antenna_elevation_rad'].text()=='45.000'
    assert 'PAUSED' in panel.sample_note.text() and '101' in panel.sample_note.text()
    panel.tabs.setCurrentIndex(1);panel.last_update=0;panel.present([row],'COMPLETED',101)
    assert panel.plot_curves[0][0].getData()[1].tolist()==[.125]
    assert import_project(project).physics_identity==before
    panel.close()


def test_experiment_widget_preserves_qt_dpi_metric_method(app,tmp_path):
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    from PySide6.QtGui import QPaintDevice
    widget=ExperimentsWidget(SimpleNamespace(),tmp_path)
    assert callable(widget.metric)
    assert widget.metric(QPaintDevice.PaintDeviceMetric.PdmDpiX)>0
    widget.timer.stop();widget.close()
