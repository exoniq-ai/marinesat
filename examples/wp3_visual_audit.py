"""Visible Qt before/after layout evidence; no scientific implementation changes."""
import json,sys,time,multiprocessing
from pathlib import Path
from unittest.mock import patch
from PySide6.QtWidgets import QApplication,QFileDialog,QMessageBox
from PySide6.QtCore import QTimer
from marine_sat_sim.gui.main import MainWindow

def run(destination):
    out=Path(destination).resolve();out.mkdir(parents=True,exist_ok=False)
    app=QApplication.instance() or QApplication([]);app.setQuitOnLastWindowClosed(False)
    w=MainWindow(out/'runs');w.resize(1540,960);w.show();sizes={}
    def pump(seconds=.5):
        end=time.monotonic()+seconds
        while time.monotonic()<end:app.processEvents();time.sleep(.01)
    def shot(name):
        pump();w.grab().save(str(out/(name+'.png')))
        available=w.screen().availableGeometry()
        sizes[name]=dict(window=[w.width(),w.height()],viewport=[w.viewport.width(),w.viewport.height()],dpr=w.devicePixelRatioF(),available=[available.width(),available.height()])
    try:
        pump(1);shot('startup');w.showMaximized();shot('maximized');w.showNormal()
        for index,name in [(1,'model'),(3,'plots'),(4,'telemetry'),(6,'experiments'),(8,'configuration')]:
            w.tabs.setCurrentIndex(index);shot(name)
        w.tabs.setCurrentIndex(2);w.select_component('az_motor');w.components_workspace.locate();shot('antenna_inspector')
        for size in [(1100,650),(1366,768),(1920,1080)]:
            w.resize(*size);shot('resize_'+str(size[0]))
        w.resize(1540,960)
        evidence=Path('outputs/wp2_20261020/bench_regression/acceptance.json')
        runs=json.loads(evidence.read_text())['runs'];w.load_replay(Path(runs['baseline'])/'results.csv');pump();w.pause();shot('replay')
        with patch.object(QFileDialog,'getSaveFileName',return_value=(str(out/'export.csv'),'')):w.export('csv')
        shot('export')
        paths=iter([runs['baseline'],runs['az_motor']])
        def capture_dialog():
            d=app.activeModalWidget()
            if d:d.grab().save(str(out/'compare.png'));d.accept()
        QTimer.singleShot(500,capture_dialog)
        with patch.object(QFileDialog,'getExistingDirectory',side_effect=lambda *a,**k:next(paths)):w.compare_stored_runs()
        (out/'geometry.json').write_text(json.dumps(sizes,indent=2))
    finally:w.dirty=False;w.close();pump()

if __name__=='__main__':multiprocessing.freeze_support();run(sys.argv[1])
