"""Actual native UI evidence for Milestone 0.5 (never writes older milestones)."""
import json
import time
from pathlib import Path
from PySide6.QtCore import Qt,QItemSelectionModel
from PySide6.QtWidgets import QApplication,QDialog
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.experiments import ExperimentWizard
from marine_sat_sim.experiments.models import *
from marine_sat_sim.experiments.store import Store,atomic_json
from marine_sat_sim.experiments.export import export_experiment

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'outputs/milestone_0_5'


def run():
    app=QApplication.instance() or QApplication([]);window=MainWindow(OUT/'gui_interactive')
    window.show();window.tabs.setCurrentIndex(6);widget=window.experiments
    checks={};intervals=[];last=time.perf_counter()
    def spin(seconds=.2):
        nonlocal last
        end=time.perf_counter()+seconds
        while time.perf_counter()<end:
            app.processEvents();now=time.perf_counter();intervals.append(now-last);last=now;time.sleep(.005)
    def shot(name,target=window):
        spin();path=OUT/'screenshots'/name;path.parent.mkdir(parents=True,exist_ok=True)
        assert target.grab().save(str(path))
    try:
        spin();shot('01_experiments_workspace.png')
        wizard=ExperimentWizard(window.project,window);wizard.show();spin();shot('02_new_experiment.png',wizard)
        wizard.name.setText('GUI sea state response — software demonstration')
        wizard.question.setPlainText('How do the synthetic fixture outputs change across the selected sea states?')
        wizard.scenarios.item(0,7).setText('0.10')
        wizard.add_sweep(ParameterSweep(path='scenario.hs_m',values=[.3,1,2]))
        wizard.add_sweep(ParameterSweep(path='scenario.tp_s',values=[5,7]))
        wizard.seed_mode.setCurrentText('REPLICATES');wizard.seed_count.setValue(2)
        wizard.tabs.setCurrentIndex(3);shot('03_parameter_sweep.png',wizard)
        definition=wizard.collect();p=preview(definition);checks['wizard_factorial_preview']=p.configurations==6 and p.total_runs==12
        wizard.reject();store=Store.create(OUT/'gui_experiments',definition);widget.install(store);spin()
        checks['real_experiments_tab']=window.tabs.tabText(6)=='Experiments'
        checks['generated_run_table']=widget.table.rowCount()==12
        shot('04_generated_run_table.png');widget.start_batch();spin(.15);shot('05_batch_running.png')
        widget.pause();checks['queue_pause']=widget.runner.paused.is_set();widget.resume()
        deadline=time.perf_counter()+90;intervals.clear();last=time.perf_counter()
        while widget.active and time.perf_counter()<deadline:spin(.05)
        checks['batch_finished']=not widget.active and widget.runner.error is None
        if not checks['batch_finished']:
            atomic_json(OUT/'gui_failure.json',dict(error=widget.runner.error,active=widget.active,events=widget.events.toPlainText()))
            raise RuntimeError(widget.runner.error or 'GUI batch timeout')
        widget.poll();checks['all_runs_complete']=all(r.status=='COMPLETED' for r in widget.records)
        checks['gui_heartbeat_during_batch']=len(intervals)>20 and max(intervals)<1.0
        batch_poll_max_ms=max(intervals)*1000
        shot('06_batch_completed.png')
        widget.filter.setText('COMPLETED');checks['result_filter']=not any(widget.table.isRowHidden(i) for i in range(12));widget.filter.clear()
        widget.tabs.setCurrentIndex(2)
        for kind in ['Scatter','Line','Error bars','Box plot']:
            # Restrict to one fixed Tp for the line (X uniquely identifies configurations).
            original=widget.records
            if kind=='Line':widget.records=[r for r in original if r.scenario.tp_s==5]
            widget.kind.setCurrentText(kind);widget.draw();checks['plot_'+kind]=len(widget.plot.items())>0
            widget.records=original
        widget.kind.setCurrentText('Error bars');widget.draw();shot('07_experiment_results.png')
        widget.comparison();checks['paired_comparison']='PAIRED' in widget.comparison_text.toPlainText();shot('08_comparison.png')
        widget.tabs.setCurrentIndex(2);widget.kind.setCurrentText('Response map');widget.draw();shot('09_heatmap_or_response_map.png')
        widget.tabs.setCurrentIndex(0);widget.table.selectRow(0);widget.show_detail();widget.tabs.setCurrentIndex(1)
        checks['run_detail_provenance']='PHYSICAL VALIDATION PENDING' in widget.detail.toPlainText();shot('10_run_detail.png')
        widget.overlay();checks['time_series_overlay']=len(widget.time_plot.listDataItems())==1
        widget.replay();spin();checks['completed_run_replay']=window.replay is not None and len(window.replay.rows)==51
        checks['raw_matches_replay']=store.rows(widget.single())==window.replay.rows
        record=widget.single();expected=store.rows(record)
        window.install_project(record.project.model_copy(deep=True),None);window.run()
        deadline=time.perf_counter()+30
        while window.controller.thread and window.controller.thread.is_alive() and time.perf_counter()<deadline:spin(.05)
        checks['actual_gui_run_completed']=window.controller.state=='COMPLETED'
        checks['actual_gui_vs_headless_exact']=window.controller.bus.all_rows()==expected
        window.tabs.setCurrentIndex(6)
        export=OUT/'export_validation'/('gui-'+uid());export_experiment(store,export)
        checks['csv_and_mat_export']=(export/'experiment.mat').is_file() and (export/'metrics.csv').is_file()
        checks['portable_reopen']=len(Store(store.folder).records())==12
        checks['frozen_clone']=store.experiment.clone().id!=store.experiment.id
        checks['ensemble_table']=widget.ensemble_table.rowCount()>0
        result=dict(passed=all(checks.values()),checks=checks,batch_gui_poll_max_ms=batch_poll_max_ms,
            screenshots=[p.name for p in (OUT/'screenshots').glob('*.png')],experiment=str(store.folder.relative_to(ROOT)))
        atomic_json(OUT/'gui_test_report.json',result);print(json.dumps(result,indent=2));assert result['passed']
    finally:
        if widget.active:widget.cancel(True);widget.runner.thread.join(30)
        window.dirty=False;window.close();app.processEvents()


def review_saved():
    app=QApplication.instance() or QApplication([]);window=MainWindow(OUT/'gui_interactive')
    try:
        report=json.loads((OUT/'gui_test_report.json').read_text(encoding='utf-8'))
        window.experiments.install(Store(ROOT/report['experiment']));window.show();window.tabs.setCurrentIndex(6)
        widget=window.experiments;widget.tabs.setCurrentIndex(2);widget.kind.setCurrentText('Response map');widget.draw()
        until=time.perf_counter()+.7
        while time.perf_counter()<until:app.processEvents();time.sleep(.01)
        assert window.grab().save(str(OUT/'screenshots/09_heatmap_or_response_map.png'))
        checks=dict(sequential_color_legend='blue (low)' in widget.plot_note.text() and 'amber (high)' in widget.plot_note.text(),
            loaded_completed_results=all(r.status=='COMPLETED' for r in widget.records),ensemble_rows=widget.ensemble_table.rowCount()>0)
        atomic_json(OUT/'visual_review.json',dict(passed=all(checks.values()),checks=checks));assert all(checks.values())
    finally:
        window.dirty=False;window.close();app.processEvents()


if __name__=='__main__':
    import sys
    review_saved() if '--review' in sys.argv else run()
