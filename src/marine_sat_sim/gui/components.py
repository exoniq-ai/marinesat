"""Native offline catalog, explicit compatibility and transactional replacement UI."""
import json
from pathlib import Path
from marine_sat_sim.locations import workspace_root
import numpy as np
from PySide6.QtCore import Qt,QSize,Signal
from PySide6.QtGui import QIcon
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (QWidget,QDialog,QVBoxLayout,QHBoxLayout,QFormLayout,QLabel,QPushButton,QLineEdit,
    QPlainTextEdit,QComboBox,QCheckBox,QTableWidget,QTableWidgetItem,QListWidget,QListWidgetItem,QTabWidget,
    QDialogButtonBox,QMessageBox,QFileDialog,QDoubleSpinBox,QAbstractItemView,QSplitter,QToolButton,QSizePolicy,QScrollArea)
from marine_sat_sim.components.models import *
from marine_sat_sim.components.catalog import assembly_for,generic_catalog
from marine_sat_sim.components.compatibility import ranked_candidates
from marine_sat_sim.components.bench import compatibility, LABELS
from marine_sat_sim.components.service import replace,relocate,undo,health,custom_definition,export_configuration
from .icons import pixmap
from . import engineering_view as ev
from .product_assets import (preview,short_name,key_values,catalog_with_visual_candidates,catalog_with_real_products,
    is_real,is_edited_real,datasheet_envelope,visual_label,parameter_status)
from marine_sat_sim.application.component_extension import interface_notes


def library_may_close(main,action):
    """Installing a project closes the Component Library: its unsaved configuration is asked about first (MainWindow.confirm_library_close)."""
    ask=getattr(main,'confirm_library_close',None)
    return ask is None or ask(action)


def envelope_text(d):
    """'Datasheet envelope' for a manufacturer-specified envelope, 'Synthetic envelope' for the fixture value (A4-07)."""
    if d.envelope_m is None:return 'Envelope: UNKNOWN / NOT PROVIDED'
    return ('Datasheet envelope' if datasheet_envelope(d) else 'Synthetic envelope')+f': {d.envelope_m} m'+('' if datasheet_envelope(d) else ' (synthetic compatibility context)')


def status_suffix(p):
    """' (DERIVED)' / ' (MODEL SETTING)' next to a physics-active value whose provenance says so; '' otherwise."""
    status=parameter_status(p)
    return f' ({status})' if status in ('DERIVED','MODEL SETTING') else ''


def action(layout,label,callback):
    b=QPushButton(label);b.clicked.connect(callback);layout.addWidget(b);return b


def parameter_table(definition,candidate=None):
    table=QTableWidget();table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    table.setColumnCount(6 if candidate else 5);table.setHorizontalHeaderLabels(['Parameter','Installed','Candidate','Unit / effect','Provenance','Source'] if candidate else ['Parameter','Value [unit]','Effect / binding','Provenance','Source'])
    left={p.key:p for p in definition.parameter_set.parameters};right={p.key:p for p in candidate.parameter_set.parameters} if candidate else {}
    keys=list(dict.fromkeys([*left,*right]));table.setRowCount(len(keys))
    for i,key in enumerate(keys):
        p=left.get(key) or right[key];old=left.get(key);new=right.get(key)
        unknown='UNKNOWN / NOT PROVIDED';values=[key,str(old.value) if old and old.value is not None else unknown]
        if candidate:values += [str(new.value) if new and new.value is not None else unknown,p.unit+' / '+p.effect,ev.provenance_label(new or old),p.provenance.source]
        else:values=[key,values[1]+' ['+p.unit+']',p.effect+' / '+str(p.binding or 'no solver binding'),ev.provenance_label(p),p.provenance.source]
        for j,value in enumerate(values):
            item=QTableWidgetItem(value);item.setToolTip(value)
            if candidate and old and new and old.value!=new.value:item.setBackground(Qt.GlobalColor.darkCyan)
            table.setItem(i,j,item)
    table.resizeColumnsToContents();table.horizontalHeader().setStretchLastSection(True);return table


def interface_table(definition):
    """Interfaces of a definition as a table with units in the headers; an absent value reads UNKNOWN. Cells are selectable and carry their full text as tooltip."""
    rows=ev.interface_rows(definition);table=QTableWidget(len(rows),len(ev.INTERFACE_HEADERS));table.setObjectName('componentInterfaces')
    table.setHorizontalHeaderLabels(ev.INTERFACE_HEADERS);table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    for r,row in enumerate(rows):
        for c,value in enumerate(row):
            item=QTableWidgetItem(value);item.setToolTip(value);table.setItem(r,c,item)
    table.resizeColumnsToContents();table.horizontalHeader().setStretchLastSection(True)
    table.setMaximumHeight(34+30*max(1,len(rows)));return table


class DefinitionDetail(QWidget):
    def __init__(self,d,instance=None,result=None):
        super().__init__();layout=QVBoxLayout(self);top=QHBoxLayout();layout.addLayout(top)
        icon=QLabel();icon.setPixmap(preview(d,170,96));top.addWidget(icon)
        title=QLabel(d.name);title.setWordWrap(True);title.setStyleSheet('font-size:17px;font-weight:600');top.addWidget(title,1)
        status=QLabel(d.provenance.origin+' / PHYSICAL VALIDATION NOT PERFORMED / '+visual_label(d)+(
            '\nOperator-edited copy of '+short_name(d)+': parameter provenance reset by the catalog service (core limitation)' if is_edited_real(d) else ''));status.setWordWrap(True);layout.addWidget(status)
        info=QLabel(f'Definition: {d.id}\nType: {d.category} · Revision: {d.revision}\nManufacturer: {d.manufacturer or "UNKNOWN / NOT PROVIDED"}\nModel/part: {d.model_number or "NOT PROVIDED"} / {d.part_number or "NOT PROVIDED"}\nPhysics model: {d.physics_model}\nParameter set: {d.parameter_set.id} / {d.parameter_set.revision}\nHousing mass: {d.housing_mass_kg if d.housing_mass_kg is not None else "UNKNOWN / NOT PROVIDED"}\n{envelope_text(d)}\nDocuments: '+(', '.join(x.reference for x in d.documentation) or 'NOT PROVIDED'))
        info.setWordWrap(True);info.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse);layout.addWidget(info)
        if instance:
            label=QLabel(f'Instance: {instance.id}\nParent: {instance.parent_instance_id}\nSlot: {instance.slot_id}\nInstallation (position [m], orientation [rad]):\n'+ev.model_text(instance.installation));label.setWordWrap(True);layout.addWidget(label)
        desc=QLabel(d.description);desc.setWordWrap(True);layout.addWidget(desc)
        layout.addWidget(parameter_table(d),1)
        layout.addWidget(QLabel('INTERFACES'));layout.addWidget(interface_table(d))
        explanation=QPlainTextEdit();explanation.setReadOnly(True);explanation.setMaximumHeight(150)
        notes=interface_notes(d)
        explanation.setPlainText('\n'.join(notes)+('\n\n' if notes and result else '')+(result.state+'\n'+'\n'.join(result.reasons) if result else ''))
        layout.addWidget(explanation)


class ReplacementDialog(QDialog):
    def __init__(self,installed,candidate,slot,parent=None):
        super().__init__(parent);self.setWindowTitle('Compare and replace — engineering parameters');self.resize(1050,680)
        self.result=compatibility(candidate,slot);layout=QVBoxLayout(self)
        layout.addWidget(QLabel('INSTALLED: '+installed.name+' — '+visual_label(installed)+'\nCANDIDATE: '+candidate.name+' — '+visual_label(candidate)+'\nPreviews are never manufacturer CAD.'))
        layout.addWidget(parameter_table(installed,candidate))
        notes=interface_notes(candidate)
        self.explanation=QPlainTextEdit(LABELS[self.result.state]+'\n'+'\n'.join(k+': '+LABELS[v] for k,v in self.result.checks.items())+'\n'+'\n'.join(self.result.reasons)+('\n'+'\n'.join(notes) if notes else ''));self.explanation.setReadOnly(True);layout.addWidget(self.explanation)
        self.reason=QLineEdit('User component replacement');layout.addWidget(self.reason)
        self.ack=QCheckBox('I acknowledge conditional/unknown compatibility and user-provided data');layout.addWidget(self.ack)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel);layout.addWidget(buttons)
        ok=buttons.button(QDialogButtonBox.StandardButton.Ok);ok.setText('INSTALL COMPONENT');installable=self.result.state in ('COMPATIBLE','CONDITIONALLY COMPATIBLE');ok.setEnabled(installable)
        ok.setToolTip('Install the candidate (transactional, animated installation).' if installable else
                      'Disabled: '+LABELS[self.result.state]+' — '+'; '.join(k+': '+LABELS[v] for k,v in self.result.checks.items() if v not in ('COMPATIBLE','CONDITIONALLY COMPATIBLE'))+'. '+' '.join(self.result.reasons))
        buttons.accepted.connect(self.submit);buttons.rejected.connect(self.reject)
    def submit(self):
        if self.result.state not in ('COMPATIBLE','CONDITIONALLY COMPATIBLE'):return
        if self.result.state!='COMPATIBLE' and not self.ack.isChecked():QMessageBox.warning(self,'Acknowledgement required','Read and acknowledge the compatibility explanation.');return
        self.accept()


class CustomDialog(QDialog):
    def __init__(self,template,parent=None):
        super().__init__(parent);self.template=template;self.definition=None;self.setWindowTitle('Create custom component — USER PROVIDED');self.resize(850,700)
        layout=QVBoxLayout(self);form=QFormLayout();layout.addLayout(form);self.name=QLineEdit('Custom '+template.category.value.lower());self.notes=QPlainTextEdit('User-provided engineering parameter set; not manufacturer verified')
        form.addRow('Name',self.name);form.addRow('Provenance / description',self.notes)
        self.manufacturer=QLineEdit();self.model=QLineEdit();self.part=QLineEdit()
        for caption,editor in [('Manufacturer (user claim)',self.manufacturer),('Model',self.model),('Part number',self.part)]:
            editor.setPlaceholderText('UNKNOWN if omitted');form.addRow(caption,editor)
        layout.addWidget(QLabel('Interfaces/envelope inherit the selected generic template. Motor electrical limits update compatibility automatically.\nOnly implemented inputs are editable. Rotor transverse inertia is J/2; fixed scheduler = 100 Hz.'))
        self.values={}
        for p in template.parameter_set.parameters:
            if p.effect!='PHYSICS-ACTIVE':continue
            edit=QLineEdit(str(p.value));edit.setObjectName('custom_'+p.key);self.values[p.key]=edit;form.addRow(p.key+' ['+p.unit+'] · '+p.effect,edit)
        self.ack=QCheckBox('I acknowledge these user-provided inputs and inherited generic interfaces are not manufacturer verified.')
        layout.addWidget(self.ack)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Save|QDialogButtonBox.StandardButton.Cancel);layout.addWidget(buttons);buttons.accepted.connect(self.submit);buttons.rejected.connect(self.reject)
        save=buttons.button(QDialogButtonBox.StandardButton.Save);save.setEnabled(False);save.setToolTip('Disabled: acknowledge the user-provided inputs first.')
        self.ack.toggled.connect(lambda checked:(save.setEnabled(checked),save.setToolTip('Save the USER PROVIDED definition.' if checked else 'Disabled: acknowledge the user-provided inputs first.')))
    def submit(self):
        if not self.ack.isChecked():return
        try:
            from .numbers import parse_decimal
            values={k:parse_decimal(v.text()) for k,v in self.values.items()}
            if 'counts_per_revolution' in values:
                if int(values['counts_per_revolution'])!=values['counts_per_revolution']:raise ValueError('Encoder counts must be integer')
                values['counts_per_revolution']=int(values['counts_per_revolution'])
            self.definition=custom_definition(self.template,self.name.text(),values,self.notes.toPlainText())
            self.definition.manufacturer=self.manufacturer.text().strip() or None
            self.definition.model_number=self.model.text().strip() or None
            self.definition.part_number=self.part.text().strip() or None
            self.accept()
        except Exception as exc:QMessageBox.warning(self,'Invalid component',str(exc))


class InstallationDialog(QDialog):
    def __init__(self,workspace):
        super().__init__(workspace.main);self.workspace=workspace;self.instance_id=workspace.selected_id
        self.setWindowTitle('IMU installation — body-fixed kinematic support');self.resize(640,480);layout=QVBoxLayout(self);form=QFormLayout();layout.addLayout(form)
        a=assembly_for(workspace.main.project);i=a.instances[self.instance_id]
        self.slots=QComboBox()
        for slot in a.slots.values():
            if Category.IMU in slot.allowed_categories:self.slots.addItem(slot.name,slot.id)
        self.slots.setCurrentIndex(self.slots.findData(i.slot_id));form.addRow('Mounting slot',self.slots)
        self.angles=[]
        for label,value in zip(['Roll [deg]','Pitch [deg]','Yaw [deg]'],np.rad2deg(i.installation.orientation_rpy_rad)):
            from .numbers import DecimalSpinBox;edit=DecimalSpinBox();edit.setRange(-60,60);edit.setDecimals(3);edit.setValue(value);self.angles.append(edit);form.addRow(label,edit)
        self.info=QLabel();self.info.setWordWrap(True);form.addRow(self.info);self.slots.currentIndexChanged.connect(self.update_info);self.update_info()
        layout.addWidget(QLabel('Body-fixed offsets: tangential + centripetal acceleration, sensor-axis rotation.\nAZ/EL moving-frame sensor physics: NOT YET MODELED.\nClick highlighted 3D mounting points to select a supported slot.'))
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Apply|QDialogButtonBox.StandardButton.Close);layout.addWidget(buttons)
        buttons.button(QDialogButtonBox.StandardButton.Apply).clicked.connect(lambda:workspace.safe(self.apply));buttons.rejected.connect(self.close)
        workspace.main.viewport.show_slots(True)
    def update_info(self):
        slot=assembly_for(self.workspace.main.project).slots[self.slots.currentData()];self.info.setText(slot.placement_support+'\n'+ev.model_text(slot.transform))
    def select_slot(self,key):
        index=self.slots.findData(key)
        if index>=0:self.slots.setCurrentIndex(index)
    def apply(self):
        if not library_may_close(self.workspace.main,'Change installation'):return
        p=relocate(self.workspace.main.project,self.instance_id,self.slots.currentData(),tuple(np.deg2rad([e.value() for e in self.angles])))
        self.workspace.apply_project(p,self.instance_id);self.close()
    def closeEvent(self,event):self.workspace.main.viewport.show_slots(False);super().closeEvent(event)


class ComponentsWorkspace(QWidget):
    view_changed=Signal()
    def __init__(self,main):
        super().__init__();self.main=main;self.selected_id='az_motor';self.candidate_id='generic.motor.baseline';self.installation_dialog=None;self.catalog=generic_catalog()
        layout=QVBoxLayout(self);layout.addWidget(QLabel('ENGINEERING COMPONENTS  /  One instance identity across assembly, graph and experiments'))
        layout.addWidget(QLabel('SYNTHETIC / USER PROVIDED · PHYSICAL VALIDATION PENDING · VISUAL FIDELITY OPEN'))
        bar=QHBoxLayout();layout.addLayout(bar)
        action(bar,'Locate in 3D',lambda:self.safe(self.locate));action(bar,'Locate in Model Builder',lambda:self.main.tabs.setCurrentIndex(1))
        self.installation_button=action(bar,'Change installation',lambda:self.safe(self.installation));self.custom_button=action(bar,'Create custom',lambda:self.safe(self.custom))
        action(bar,'Reverse last change',lambda:self.safe(self.reverse_last))
        action(bar,'Export configuration',lambda:self.safe(self.export))
        action(bar,'Compare component experiment',lambda:self.safe(self.compare_experiment))
        self.tabs=QTabWidget();layout.addWidget(self.tabs)
        catalog_page=QWidget();cl=QVBoxLayout(catalog_page);filters=QHBoxLayout();cl.addLayout(filters)
        self.search=QLineEdit();self.search.setPlaceholderText('Search name, category, interface, tags');filters.addWidget(self.search)
        self.category=QComboBox();self.category.addItem('All categories','');[self.category.addItem(c.value,c.value) for c in Category];filters.addWidget(self.category)
        self.compatible=QCheckBox('Compatible with selected slot');self.compatible.setChecked(True);filters.addWidget(self.compatible)
        self.active_only=QCheckBox('Physics-active');filters.addWidget(self.active_only)
        self.list=QListWidget();self.list.setMinimumWidth(280);self.details=QWidget();self.details_layout=QVBoxLayout(self.details)
        self.list.setViewMode(QListWidget.ViewMode.IconMode);self.list.setResizeMode(QListWidget.ResizeMode.Adjust)
        self.list.setMovement(QListWidget.Movement.Static);self.list.setWordWrap(True)
        self.list.setIconSize(QSize(190,110));self.list.setGridSize(QSize(220,215));self.list.setSpacing(8)
        self.list.setStyleSheet('QListWidget::item {background:#102735; border:1px solid #315368; border-radius:5px; padding:10px;} QListWidget::item:selected {background:#164b70; border:1px solid #2aa7ef;} QListWidget::item:hover {border:1px solid #66badd;}')
        split=QSplitter();split.addWidget(self.list);split.addWidget(self.details);split.setStretchFactor(1,2);cl.addWidget(split)
        action(cl,'Compare / replace selected alternative',lambda:self.safe(self.replace_selected));self.tabs.addTab(catalog_page,'Catalog / alternatives')
        self.health_text=QPlainTextEdit();self.health_text.setReadOnly(True);self.tabs.addTab(self.health_text,'Configuration health')
        self.bom=QTableWidget(0,6);self.bom.setHorizontalHeaderLabels(['Instance / parent','Category','Installed definition','Parameter set','Slot','Provenance']);self.bom.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers);self.bom.horizontalHeader().setStretchLastSection(True);self.tabs.addTab(self.bom,'Component list / hierarchy')
        self.comparison_text=QPlainTextEdit();self.comparison_text.setReadOnly(True);self.tabs.addTab(self.comparison_text,'Component experiment comparison')
        self.comparison_job=None;self.comparison_timer=QTimer(self);self.comparison_timer.setInterval(300);self.comparison_timer.timeout.connect(self.poll_comparison)
        self.search.textChanged.connect(self.refresh_catalog);self.category.currentIndexChanged.connect(self.refresh_catalog);self.compatible.toggled.connect(self.refresh_catalog);self.active_only.toggled.connect(self.refresh_catalog)
        self.list.currentItemChanged.connect(self.show_candidate);self.refresh()
    def safe(self,fn):
        try:return fn()
        except Exception as exc:self.main.report_error('Component operation was not applied',exc)
    def writable(self):
        self.main.require_editable()
        if (self.comparison_job and self.comparison_job.active) or self.main.locked or self.main.experiments.active or (self.main.controller.thread and self.main.controller.thread.is_alive()):raise ValueError('Stop live/replay/batch execution before editing components')
    def current_project(self):return getattr(self.main,'component_replay_project',None) or self.main.project
    def refuse_under_design(self,instance_id,action):
        """A DRIVE DESIGN record binds both motors and the shared ratio at run start: a catalog change of those roles would show as installed and never run."""
        from marine_sat_sim.drive_design.apply import DRIVE_ROLES,active_record
        project=self.main.project;record=active_record(project)
        role=next((c.type for c in project.graph.components if c.id==instance_id),None)
        if record and role in DRIVE_ROLES:
            raise ValueError(f"REVERT DESIGN FIRST: {action} of {instance_id} is refused. The DRIVE DESIGN record ({record.get('label')}) sets this role for every run, so the change would not reach the run. REVERT TO BASELINE, then change the component; or select another drive in DRIVE DESIGN.")
    def refuse_experiment(self):
        from .experiments import batch_refusal
        refusal=batch_refusal(self.main.project,name='COMPONENT EXPERIMENT')
        if refusal:raise ValueError(refusal)
    def reverse_last(self):
        """Undo of the last component change. The history is not touched when it is refused."""
        self.writable();project=self.main.project;a=assembly_for(project)
        if not a.history:raise ValueError('No replacement/installation history')
        instance_id=a.history[-1].instance_id
        self.refuse_under_design(instance_id,'Undo')
        if library_may_close(self.main,'Undo'):self.apply_project(undo(project),instance_id)
    def pending_edits(self):
        """Physics parameters typed in the open inspector, not installed yet (gui/run_gate)."""
        from .run_gate import component_inspector_changes
        return component_inspector_changes(self.main)
    def apply_pending(self):
        apply=getattr(self.main.inspector.widget(),'apply_physics',None)
        if apply is None:raise ValueError('The inspector page changed: use Apply physics parameters.')
        apply()
    def refresh(self):
        a=assembly_for(self.current_project());self.catalog=catalog_with_real_products(a)
        if self.selected_id not in a.instances:self.selected_id=next(iter(a.instances))
        self.health_text.setPlainText('Configuration compatibility is NOT physical validation.\n\n'+ev.readable_text({key:result.model_dump(mode='json') for key,result in health(a).items()}))
        self.bom.setRowCount(len(a.instances))
        self.refresh_toolbar(a)
        for row,i in enumerate(a.instances.values()):
            d=a.definitions[i.definition_id]
            for col,value in enumerate([i.id+' / '+str(i.parent_instance_id),d.category,d.name,d.parameter_set.id,i.slot_id,d.provenance.origin]):self.bom.setItem(row,col,QTableWidgetItem(str(value)))
        self.refresh_catalog()
    def refresh_toolbar(self,a=None):
        """'Change installation' / 'Create custom' are disabled with the reason instead of raising on click (A4-08)."""
        a=a or assembly_for(self.current_project());d=a.definitions[a.instances[self.selected_id].definition_id]
        locked=bool(getattr(self.main,'locked',False))
        imu=d.category==Category.IMU;self.installation_button.setEnabled(imu and not locked)
        self.installation_button.setToolTip('Open the body-fixed IMU installation editor (slot and orientation).' if self.installation_button.isEnabled() else
            'Disabled: '+('installation is locked while simulation / replay is running.' if locked else f'only the IMU placement editor is modeled (selected: {self.selected_id}, {d.category}); other placement editors are NOT YET MODELED.'))
        supported=d.category in (Category.MOTOR,Category.ENCODER,Category.IMU,Category.CURRENT_SENSOR);self.custom_button.setEnabled(supported and not locked)
        self.custom_button.setToolTip('Create a USER PROVIDED variant from the installed template.' if self.custom_button.isEnabled() else
            'Disabled: '+('installation is locked while simulation / replay is running.' if locked else f'custom editor supports motors, encoders, IMUs and current sensors (selected: {self.selected_id}, {d.category}).'))
    def select(self,key):
        a=assembly_for(self.current_project())
        if key in a.instances:
            self.selected_id=key;self.candidate_id=a.instances[key].definition_id;self.refresh_toolbar(a);self.refresh_catalog()
    def choose_candidate(self,key):
        if key not in self.catalog.definitions:return
        self.candidate_id=key
        for n in range(self.list.count()):
            if self.list.item(n).data(Qt.ItemDataRole.UserRole)==key:
                self.list.setCurrentRow(n);break
        self.view_changed.emit()
    def refresh_catalog(self,*args):
        a=assembly_for(self.current_project());i=a.instances[self.selected_id];slot=a.slots[i.slot_id];self.list.clear()
        candidates=ranked_candidates(self.catalog,slot,self.search.text(),True) if self.compatible.isChecked() else [(d,compatibility(d,slot)) for d in self.catalog.search(self.search.text())]
        for d,result in candidates:
            if self.category.currentData() and d.category!=self.category.currentData():continue
            if self.active_only.isChecked() and not any(p.effect=='PHYSICS-ACTIVE' for p in d.parameter_set.parameters):continue
            item=QListWidgetItem(short_name(d)+'\n'+key_values(d)+'\n'+('INSTALLED · ' if d.id==i.definition_id else '')+result.state+'\n'+d.provenance.origin)
            item.setIcon(QIcon(preview(d,190,110)))
            item.setToolTip(d.id+'\n'+('Representative illustration (proportions from the datasheet envelope) — not manufacturer CAD' if is_real(d) or is_edited_real(d) else 'Generic synthetic product illustration — not manufacturer CAD')+'\n'+'\n'.join(result.reasons))
            item.setData(Qt.ItemDataRole.UserRole,d.id);self.list.addItem(item)
        target=next((n for n in range(self.list.count()) if self.list.item(n).data(Qt.ItemDataRole.UserRole)==i.definition_id),0)
        if self.list.count():self.list.setCurrentRow(target)
        self.view_changed.emit()
    def show_candidate(self,*args):
        while self.details_layout.count():
            widget=self.details_layout.takeAt(0).widget()
            if widget:
                widget.hide();widget.setParent(None);widget.deleteLater()
        item=self.list.currentItem()
        if not item:return
        self.candidate_id=item.data(Qt.ItemDataRole.UserRole)
        d=self.catalog.definitions[self.candidate_id];a=assembly_for(self.current_project());i=a.instances[self.selected_id]
        self.details_layout.addWidget(DefinitionDetail(d,result=compatibility(d,a.slots[i.slot_id])))
        self.view_changed.emit()
    def commit_replacement(self,definition,reason,acknowledge):
        """Catalog Replace / Install. The next Run compiles this definition."""
        self.writable()
        from .replacement_capability import executable,capability
        if not executable(definition):raise ValueError(capability(definition))
        instance_id=self.selected_id
        self.refuse_under_design(instance_id,'Install')
        if not library_may_close(self.main,'Install'):return
        a=assembly_for(self.main.project)
        result=compatibility(definition,a.slots[a.instances[instance_id].slot_id])
        if result.state not in ('COMPATIBLE','CONDITIONALLY COMPATIBLE'):
            raise ValueError(LABELS[result.state]+': '+'; '.join(result.reasons))
        project=replace(self.main.project,instance_id,definition,reason,acknowledge)
        self.main.installation.begin(project,instance_id,lambda:self.apply_project(project,instance_id))
    def replace_selected(self,definition=None):
        """Compare / replace. `definition` is the explicitly chosen candidate (docked catalog); without it the old tab's list selection is used."""
        self.writable()
        self.refuse_under_design(self.selected_id,'Install')
        if definition is None:
            item=self.list.currentItem()
            if not item:raise ValueError('Select a candidate')
            definition=self.catalog.definitions[self.candidate_id]
        a=assembly_for(self.main.project);i=a.instances[self.selected_id];d=definition
        dialog=ReplacementDialog(a.definitions[i.definition_id],d,a.slots[i.slot_id],self)
        if dialog.exec()==QDialog.DialogCode.Accepted:self.commit_replacement(d,dialog.reason.text(),dialog.ack.isChecked())
    def apply_project(self,project,key):
        self.writable();path=self.main.project_path;self.main.install_project(project,path);self.main.mark_dirty();self.main.select_component(key);self.refresh();self.main.tabs.setCurrentIndex(2)
        self.main.viewport.focus_selected()
    def locate(self):self.main.tabs.setCurrentIndex(2);self.main.viewport.select_component(self.selected_id);self.main.camera.setCurrentText('Selected Component');self.main.viewport.focus_selected()
    def installation(self):
        self.writable();a=assembly_for(self.main.project)
        if a.definitions[a.instances[self.selected_id].definition_id].category!=Category.IMU:raise ValueError('Select IMU; other placement editors are not yet modeled')
        self.installation_dialog=InstallationDialog(self);self.main.tabs.setCurrentIndex(2);self.installation_dialog.show()
    def custom(self):
        self.writable();a=assembly_for(self.main.project);i=a.instances[self.selected_id];template=a.definitions[i.definition_id]
        if template.category not in (Category.MOTOR,Category.ENCODER,Category.IMU,Category.CURRENT_SENSOR):raise ValueError('Custom editor supports motor and existing sensors')
        self.refuse_under_design(self.selected_id,'Custom component')
        dialog=CustomDialog(template,self)
        if dialog.exec()==QDialog.DialogCode.Accepted:
            self.commit_replacement(dialog.definition,'Install custom component',True)
    def export(self):
        parent=QFileDialog.getExistingDirectory(self,'Select parent for new configuration snapshot')
        if parent:export_configuration(self.current_project(),Path(parent)/('configuration-'+identity()))

    def compare_experiment(self,duration=.2,seeds=3,candidate=None,output_root=None):
        self.writable()
        item=self.list.currentItem()
        if candidate is None:
            if not item:raise ValueError('Select a compatible candidate in the catalog')
            candidate=self.catalog.definitions[item.data(Qt.ItemDataRole.UserRole)]
        if self.selected_id not in ('az_motor','el_motor','gearbox','encoder','imu','current_sensor'):raise ValueError('Select an executable motor, gearbox or sensor')
        self.refuse_experiment()                 # the batch runner compiles the project alone: a record or ADVANCED would be dropped silently
        confirm=getattr(self.main,'confirm_pending',None)
        if confirm is not None and not confirm('EXPERIMENT'):return
        self.refuse_experiment()                 # APPLY AND RUN may have applied a design
        from marine_sat_sim.components.experiments import ComponentComparisonJob
        root=Path(output_root) if output_root is not None else workspace_root()/'outputs/component_experiments'
        self.comparison_job=ComponentComparisonJob(self.main.project,self.selected_id,candidate,root,duration,seeds)
        self.comparison_text.setPlainText(f'Running installed/candidate comparison: same {seeds} wave seeds; {duration:g} s each.\nShort transient software demonstration, not a steady-state performance estimate.\nNo automatic component installation or tuning.');self.tabs.setCurrentIndex(3)
        self.comparison_job.start();self.comparison_timer.start()
    def poll_comparison(self):
        job=self.comparison_job
        if job and not job.active:
            from marine_sat_sim.components.bench import difference_text
            self.comparison_timer.stop()
            if job.error:
                self.comparison_text.setPlainText('Component experiment did not complete. Completed data is retained; correct the input/output location and retry. Technical details: File → Open Log.')
                self.main.report_error('Component experiment failed',RuntimeError(job.error))
            else:
                from .run_gate import record_experiment
                try:records=[str(path) for path in record_experiment(job)]
                except Exception as exc:
                    records=[];self.main.message('WARNING',f'Component experiment manifest NOT RECORDED: {exc}')
                self.comparison_text.setPlainText(difference_text(job.result['configuration_differences'])+'\n\nRUN MANIFESTS: '+(' · '.join(records) or 'NOT RECORDED')+'\n\nRESULTS (no winner score)\n'+ev.readable_text(job.result))


def inspector(main,component):
    a=assembly_for(main.components_workspace.current_project());i=a.instances[component.id];d=a.definitions[i.definition_id]
    panel=QWidget();layout=QVBoxLayout(panel);panel.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Preferred)
    title=QLabel(component.label);title.setStyleSheet('font-size:18px;font-weight:600');layout.addWidget(title)
    image=QLabel();image.setPixmap(preview(d,140,65));image.setObjectName('componentPreview');layout.addWidget(image)
    def label(text):
        value=QLabel(text);value.setWordWrap(True);value.setMinimumWidth(0);value.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Preferred)
        value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse);return value
    layout.addWidget(label(short_name(d)));layout.addWidget(label('INSTALLED · '+d.provenance.origin))
    result=compatibility(d,a.slots[i.slot_id])
    from .replacement_capability import executable,capability
    badge=label(result.state if executable(d) else capability(d));badge.setObjectName('componentCompatibility')
    badge.setStyleSheet('color:'+('#65d69a' if result.state=='COMPATIBLE' else '#ffbb70' if result.state!='INCOMPATIBLE' else '#ff7272'))
    badge.setToolTip('\n'.join(result.reasons));layout.addWidget(badge)
    source=d.manufacturer or ('Generic / Synthetic' if d.provenance.origin=='SYNTHETIC' else d.provenance.origin+' / manufacturer not provided')
    identity_label=label('Instance: '+i.id+'\nDefinition: '+d.id+'\nCategory: '+d.category+'\nSource: '+source+'\nModel: '+(d.model_number or 'NOT PROVIDED'))
    identity_label.setObjectName('componentIdentity');layout.addWidget(identity_label)
    summary=label(key_values(d)+'\nPHYSICS-ACTIVE parameters execute on the next Run; other fields retain their stated metadata/unsupported effect.')
    summary.setObjectName('componentParameterSummary');layout.addWidget(summary)
    role=getattr(component,'type',None) or i.id
    lines,activity=ev.lifecycle_lines(main,role,d,i)
    lifecycle=label('\n'.join(lines));lifecycle.setObjectName('componentLifecycle');lifecycle.setToolTip(ev.LEGEND)
    lifecycle.setProperty('activeInRun',activity);layout.addWidget(lifecycle)
    def refresh_lifecycle():
        fresh,word=ev.lifecycle_lines(main,role,d,i);lifecycle.setText('\n'.join(fresh));lifecycle.setProperty('activeInRun',word)
    def section(title,widget,opened=False):
        header=QToolButton();header.setText(title);header.setCheckable(True);header.setChecked(opened)
        header.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon);header.setArrowType(Qt.ArrowType.DownArrow if opened else Qt.ArrowType.RightArrow)
        header.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Fixed);layout.addWidget(header);layout.addWidget(widget);widget.setVisible(opened)
        header.toggled.connect(lambda checked:(widget.setVisible(checked),header.setArrowType(Qt.ArrowType.DownArrow if checked else Qt.ArrowType.RightArrow)))
    params=QWidget();form=QFormLayout(params);form.setContentsMargins(4,4,4,4);form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapAllRows)
    editors={}
    for p in d.parameter_set.parameters:
        if p.effect=='PHYSICS-ACTIVE' and isinstance(p.value,(int,float)) and not isinstance(p.value,bool):
            edit=QLineEdit(str(p.value));edit.setObjectName('physics_'+p.key)
            edit.setToolTip(p.description+'\nExecutable plant input · '+p.unit+'\n'+p.provenance.source)
            editors[p.key]=edit;form.addRow(p.key+' ['+p.unit+']'+status_suffix(p)+' · '+ev.provenance_label(p),edit)
        else:
            value=label(f'{p.value if p.value is not None else "UNKNOWN"}{"" if isinstance(p.value,str) and p.unit=="1" else " "+p.unit}\n{p.effect} · {ev.provenance_label(p)}')
            value.setToolTip(p.description+'\n'+p.provenance.source+' · not an executable plant input');form.addRow(p.key,value)
    description=label(d.description or 'No engineering description provided.');description.setObjectName('componentDescription')
    section('Engineering description',description)
    section('Technical parameters',params,opened=True)
    notes=interface_notes(d)
    interfaces=QWidget();interface_layout=QVBoxLayout(interfaces);interface_layout.setContentsMargins(0,0,0,0)
    interface_layout.addWidget(interface_table(d))
    if notes:interface_layout.addWidget(label('\n'.join(notes)))
    section('Interfaces',interfaces)
    section('Physical properties',label(f'Housing mass: {d.housing_mass_kg if d.housing_mass_kg is not None else "UNKNOWN / NOT PROVIDED"}\n{envelope_text(d)}\n{visual_label(d) if is_real(d) or is_edited_real(d) else d.visual.precision}; not manufacturer CAD'))
    section('Installation',label(f'Parent: {i.parent_instance_id}\nSlot: {i.slot_id}\nFrame: {i.installation.parent_frame}\nPosition [m]: {i.installation.position_m}\nRPY [deg]: {tuple(round(x,3) for x in np.rad2deg(i.installation.orientation_rpy_rad))}\nEffect: {i.installation.effect}'))
    if getattr(component,'type',None) in ('az_motor','el_motor','gearbox') and getattr(main,'project',None) is not None:
        from marine_sat_sim.drive_design import apply as drive_apply, mechanical_fit as fit
        am,em,g=drive_apply.installed_specs(main.project);axis_fit=fit.project_assessment(main.project,am,em,g)
        mapping={'az_motor':('az',),'el_motor':('el',),'gearbox':('az','el')}[component.type]
        lines=[(a.upper()+' · ' if component.type=='gearbox' else '')+fit.project_label(axis_fit[a]) for a in mapping]
        fit_label=label('\n'.join(lines));fit_label.setObjectName('componentMechanicalFit')
        section('Attachment & mechanical fit',fit_label)
    documents=[f'{x.kind}: {x.reference}'+(f' · revision {x.revision}' if x.revision else '')+f' · SHA-256 {x.sha256 or "UNKNOWN"}' for x in d.documentation]
    if d.provenance.source_document_hash:documents.append('Source document SHA-256 '+d.provenance.source_document_hash)
    section('Provenance & validation',label(ev.LEGEND+'\n'+d.provenance.source+'\n'+('Reference: '+d.provenance.source_url_or_reference+'\n' if d.provenance.source_url_or_reference else '')+('\n'.join(documents)+'\n' if documents else '')+'PHYSICAL VALIDATION NOT PERFORMED\n'+('Operator-edited copy of '+short_name(d)+': parameter provenance reset by the catalog service (core limitation)\n' if is_edited_real(d) else '')+'\n'.join(result.reasons)))
    # Keep actions visible while only the technical body scrolls. The outer
    # main-window inspector retains its public API for existing callers/tests.
    frame=QWidget();frame.setSizePolicy(QSizePolicy.Policy.Preferred,QSizePolicy.Policy.Ignored)
    outer=QVBoxLayout(frame);outer.setContentsMargins(2,2,2,2);outer.setSpacing(3)
    scroll=QScrollArea();scroll.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Expanding)
    scroll.setWidgetResizable(True);scroll.setWidget(panel);scroll.setMinimumHeight(100);outer.addWidget(scroll,1)
    layout=outer;frame.refresh_lifecycle=refresh_lifecycle
    def apply_physics():
        # red team D4: provenance-preserving edit (advanced/provenance) — only the edited parameters become USER OVERRIDE;
        # every other parameter keeps its origin/source, manufacturer and documentation are kept (physics values identical
        # to the core apply_executable_parameters for the same numbers: provenance is metadata).
        main.components_workspace.refuse_under_design(i.id,'Parameter edit')
        from marine_sat_sim.advanced.provenance import apply_parameter_texts
        from .numbers import parse_decimal        # the one decimal policy: '.' or ',' as the separator, anything else refused with the reason
        updated,edits=apply_parameter_texts(main.project,i.id,{key:repr(parse_decimal(editor.text())) for key,editor in editors.items()})
        if not edits:
            main.message('INFO','No executable parameter change')
            return
        if not library_may_close(main,'Apply physics parameters'):return
        main.components_workspace.apply_project(updated,i.id)
        main.message('INFO','Executable parameters installed (USER OVERRIDE: '+', '.join(sorted(edits))+'; other parameters keep their provenance). Next Run uses this component.')
    if editors:
        apply=action(layout,'Apply physics parameters',lambda:main.components_workspace.safe(apply_physics))
        apply.setObjectName('apply_physics_parameters');frame.apply_physics=apply_physics
    def change_component():
        main.integrated_catalog.open_for(i.id)
        main.catalog_dock.show();main.catalog_dock.raise_()
    change=action(layout,'CHANGE COMPONENT',change_component)
    change.setObjectName('change_component');change.setToolTip('Open the component catalog with this instance as the installation target.')
    from .workstation import FlowLayout
    locations=FlowLayout();layout.addLayout(locations)
    action(locations,'Locate in 3D',lambda:(main.components_workspace.select(i.id),main.components_workspace.locate()))
    action(locations,'Locate in Model Builder',lambda:(main.select_component(i.id),main.tabs.setCurrentIndex(1)))
    custom=action(layout,'ADD CUSTOM COMPONENT',lambda:main.components_workspace.safe(main.components_workspace.custom))
    supported=d.category in (Category.MOTOR,Category.ENCODER,Category.IMU,Category.CURRENT_SENSOR)
    custom.setEnabled(supported and not main.locked)
    custom.setToolTip('Create a USER PROVIDED variant from the installed template.' if custom.isEnabled() else
                      'Disabled: '+('installation is locked while simulation / replay is running.' if main.locked else f'custom editor supports motors, encoders, IMUs and current sensors (installed: {d.category}).'))
    if d.category==Category.IMU:action(layout,'Change installation',lambda:main.components_workspace.safe(main.components_workspace.installation))
    return frame
