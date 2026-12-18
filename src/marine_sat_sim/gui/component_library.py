"""Technical library and installed assembly, sharing the NEXT-8 configuration owner."""
import json
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QWidget,QVBoxLayout,QHBoxLayout,QSplitter,QTreeWidget,
    QTreeWidgetItem,QLineEdit,QComboBox,QTableWidget,QTableWidgetItem,QTabWidget,
    QPlainTextEdit,QLabel,QPushButton,QFileDialog,QHeaderView,QAbstractItemView)
from marine_sat_sim.components.library import load_library,install,import_component,CATEGORIES
from marine_sat_sim.parametric.assembly import component_checks,ROLE_CATEGORY
from marine_sat_sim.parametric.presentation import visual_bindings
from marine_sat_sim.application.component_extension import ALL_CATEGORIES,load_extension,representation


class ComponentLibrary(QWidget):
    def __init__(self,owner):
        super().__init__(owner);self.owner=owner;self.records=load_library(owner.catalog)
        try:self.records.update(load_extension(self.records));self.extension_error=None
        except Exception as exc:self.extension_error=str(exc)   # the original library stays usable
        self.selected_id=None;self.role='az_motor';self.category='MOTOR'
        layout=QVBoxLayout(self)
        self.banner=QLabel('ENGINEERING COMPONENT LIBRARY · Source evidence ≠ executable physics');self.banner.setFixedHeight(28);layout.addWidget(self.banner)
        split=QSplitter();layout.addWidget(split,1)
        left=QWidget();ll=QVBoxLayout(left);ll.setContentsMargins(0,0,0,0)
        self.assembly=QTreeWidget();self.assembly.setHeaderLabels(['Installed assembly','Definition'])
        self.assembly.setIndentation(10);self.assembly.setColumnWidth(0,165);self.assembly.setColumnWidth(1,220)
        ll.addWidget(self.assembly,3)
        self.categories=QTreeWidget();self.categories.setHeaderLabel('Library categories')
        for category in ALL_CATEGORIES:QTreeWidgetItem(self.categories,[category])
        ll.addWidget(self.categories,2);split.addWidget(left)
        center=QWidget();cl=QVBoxLayout(center);cl.setContentsMargins(0,0,0,0)
        self.search=QLineEdit();self.search.setPlaceholderText('Search model, part number, manufacturer or ID');cl.addWidget(self.search)
        filters=QHBoxLayout();cl.addLayout(filters)
        self.collection=QComboBox();self.collection.addItems(['All collections','MANUFACTURER COMPONENTS','GENERIC ENGINEERING COMPONENTS','USER COMPONENTS','REFERENCE-ONLY COMPONENTS'])
        self.manufacturer=QComboBox();self.manufacturer.addItem('All manufacturers')
        self.manufacturer.addItems(sorted({r.manufacturer for r in self.records.values() if r.manufacturer}))
        self.availability=QComboBox();self.availability.addItems(['All model states','Executable only','Reference / not implemented','Visual available'])
        for combo in (self.collection,self.manufacturer,self.availability):filters.addWidget(combo);combo.currentTextChanged.connect(self.populate)
        evidence_filters=QHBoxLayout();cl.addLayout(evidence_filters)
        self.provenance_filter=QComboBox();self.provenance_filter.addItems(['All provenance','MANUFACTURER_DATASHEET','GENERIC_SYNTHETIC','USER_DEFINED','REFERENCE_ONLY','UNKNOWN'])
        self.compatibility_filter=QComboBox();self.compatibility_filter.addItems(['All compatibility','PASS / WARNING only','UNKNOWN / reference only'])
        for combo in (self.provenance_filter,self.compatibility_filter):evidence_filters.addWidget(combo);combo.currentTextChanged.connect(self.populate)
        self.table=QTableWidget(0,5);self.table.setHorizontalHeaderLabels(['Component / model','Manufacturer','Physics','Representation','Installed'])
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setAlternatingRowColors(True);self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        for column,width in enumerate((230,95,125,200,90)):self.table.setColumnWidth(column,width)
        self.table.horizontalHeader().setStretchLastSection(True);cl.addWidget(self.table)
        actions=QHBoxLayout();cl.addLayout(actions)
        self.install_button=QPushButton('Install into AZ motor');actions.addWidget(self.install_button)
        self.import_button=QPushButton('Import reference JSON…');actions.addWidget(self.import_button)
        self.feedback=QLabel('Select a candidate. Reference records cannot silently replace an executable component.')
        self.feedback.setWordWrap(True);cl.addWidget(self.feedback);split.addWidget(center)
        self.inspector=QTabWidget();self.pages={}
        for name in ('Overview','Parameters','Physics model','Interfaces','Compatibility','3D / CAD','Datasheet / source','Provenance'):
            page=QPlainTextEdit();page.setReadOnly(True);self.pages[name]=page;self.inspector.addTab(page,name)
        left.setMinimumWidth(300);center.setMinimumWidth(480);self.inspector.setMinimumWidth(310)
        split.addWidget(self.inspector);split.setSizes([320,650,390])
        self.search.textChanged.connect(self.populate)
        self.categories.currentItemChanged.connect(self.choose_category)
        self.assembly.currentItemChanged.connect(self.choose_slot)
        self.table.itemSelectionChanged.connect(self.inspect_selection)
        self.install_button.clicked.connect(lambda:owner.safe(self.install_selected))
        self.import_button.clicked.connect(lambda:owner.safe(self.import_record))
        self.sync();self.populate()

    def sync(self):
        self.assembly.blockSignals(True);self.assembly.clear()
        vessel=QTreeWidgetItem(self.assembly,['Vessel','VISUAL ≠ HYDRO'])
        mount=QTreeWidgetItem(vessel,['Antenna mount','Rigid fixture'])
        antenna=QTreeWidgetItem(mount,['Antenna assembly','Existing moving-base model'])
        parents={}
        for axis in ('az','el'):parents[axis]=QTreeWidgetItem(antenna,[axis.upper()+' drive'])
        for role,d in self.owner.config.components.items():
            parent=parents.get(role[:2],antenna)
            title=role.replace('_',' ').upper()
            if role in ('encoder','controller','current_sensor'):title+=' · shared/pair model'
            item=QTreeWidgetItem(parent,[title,d.id]);item.setData(0,Qt.ItemDataRole.UserRole,role)
            if role==self.role:self.assembly.setCurrentItem(item)
        QTreeWidgetItem(antenna,['Dish / feed RF','Reference; no added RF physics'])
        for field in ('environment','hydrodynamics','satellite','orbit','rf'):
            node=getattr(self.owner.config.system,field)
            QTreeWidgetItem(vessel,[field.upper(),node.model+' · '+node.execution])
        self.assembly.expandAll();self.assembly.blockSignals(False)
        self.banner.setText('ENGINEERING COMPONENT LIBRARY · Configuration '+self.owner.config.configuration_hash[:16])
        self.install_button.setText('Install into '+self.role.replace('_',' ').upper())

    def choose_slot(self,item,*_):
        role=item.data(0,Qt.ItemDataRole.UserRole) if item else None
        if not role:return
        self.role=role;self.category=str(ROLE_CATEGORY[role]);self.owner.role.setCurrentText(role)
        self.selected_id=self.owner.config.components[role].id;self.sync();self.populate()
        if hasattr(self.owner.host,'select_component'):
            self.owner.host.select_component({'az_gearbox':'gearbox','el_gearbox':'gearbox','controller':'pid'}.get(role,role))
            # Explicit stable identity overrides legacy shared gearbox selection.
            from marine_sat_sim.visualization.component_identity import IDENTITIES
            self.owner.host.project.display['selected_component_identity']=IDENTITIES[role]

    def choose_category(self,item,*_):
        if item:self.category=item.text(0);self.populate()

    def populate(self,*_):
        query=self.search.text().lower();rows=[]
        for record in self.records.values():
            if record.component_type!=self.category:continue
            haystack=' '.join((record.display_name,record.model,record.part_number or '',record.manufacturer or '',record.component_id,record.family or '')).lower()
            if query and not all(word in haystack for word in query.split()):continue
            if self.collection.currentIndex() and record.collection!=self.collection.currentText():continue
            if self.manufacturer.currentIndex() and record.manufacturer!=self.manufacturer.currentText():continue
            if self.provenance_filter.currentIndex() and record.provenance.source_classification!=self.provenance_filter.currentText():continue
            compat=self.compatibility_filter.currentIndex()
            if compat:
                definition=self.owner.catalog.definitions.get(record.executable_definition_id)
                state=component_checks(self.owner.config,self.role,definition).state if definition else 'UNKNOWN'
                if compat==1 and state not in ('PASS','WARNING'):continue
                if compat==2 and state!='UNKNOWN':continue
            mode=self.availability.currentIndex()
            if mode==1 and not record.executable_definition_id:continue
            if mode==2 and record.executable_definition_id:continue
            if mode==3 and record.visual_status=='NO_SPECIFIC_VISUAL':continue
            rows.append(record)
        self.table.blockSignals(True);self.table.setRowCount(len(rows));selected=-1
        for row,record in enumerate(sorted(rows,key=lambda r:(r.manufacturer or '',r.display_name))):
            installed=', '.join(role for role,d in self.owner.config.components.items() if d.id==record.component_id)
            for col,value in enumerate((record.display_name,record.manufacturer or 'Generic / user',record.physics_model_status,representation(record),installed)):
                item=QTableWidgetItem(value);item.setData(Qt.ItemDataRole.UserRole,record.component_id);self.table.setItem(row,col,item)
            if record.component_id==self.selected_id:selected=row
        self.table.blockSignals(False)
        if rows:
            self.table.selectRow(max(0,selected));self.inspect_selection()
        else:
            self.selected_id=None;self.install_button.setEnabled(False)
            for page in self.pages.values():page.clear()
            self.feedback.setText('No records match. This category may require further acquisition.')

    def inspect_selection(self):
        row=self.table.currentRow()
        if row<0:return
        self.selected_id=self.table.item(row,0).data(Qt.ItemDataRole.UserRole)
        record=self.records[self.selected_id];current=self.owner.config.components[self.role]
        definition=self.owner.catalog.definitions.get(record.executable_definition_id)
        report=component_checks(self.owner.config,self.role,definition) if definition else None
        enabled=bool(report and report.state not in ('FAIL','UNKNOWN') and current.id!=record.component_id)
        self.install_button.setEnabled(enabled)
        self.pages['Overview'].setPlainText(f'Target slot: {self.role}\nINSTALLED: {current.id}\nCANDIDATE: {record.component_id}\n\n{record.display_name}\n{record.description}\n\nPart number: {record.part_number or "UNKNOWN / family record"}\nCollection: {record.collection}')
        params=record.parameters
        if definition:
            text='\n\n'.join(f'{p.key}: {p.value} {p.unit}\n{p.effect} · {p.provenance.origin}\n{p.provenance.source}' for p in definition.parameter_set.parameters)
        else:
            text='\n\n'.join(f'{getattr(p,"label","") or key}: {p.value if p.value is not None else "UNKNOWN"} {p.unit}\n{p.physics_effect} · {p.evidence.source_classification}\n{p.evidence.notes}\n{p.evidence.source_url_or_reference}' for key,p in params.items())
            if record.missing_information:text+='\n\nUNKNOWN (not in the source, never filled):\n'+'\n'.join(record.missing_information)
        self.pages['Parameters'].setPlainText(text or 'No parameter values acquired. UNKNOWN; no fallback values.')
        self.pages['Physics model'].setPlainText(record.physics_model_status+'\n'+(record.physics_model or 'No reviewed executable adapter')+'\n\nMissing:\n'+'\n'.join(record.missing_information))
        self.pages['Interfaces'].setPlainText(json.dumps([i.model_dump() for i in definition.interfaces] if definition else record.interfaces,indent=2)+'\nUndocumented physical fit remains UNKNOWN.')
        self.pages['Compatibility'].setPlainText(json.dumps(report.model_dump(),indent=2) if report else 'UNKNOWN mechanical/electrical compatibility\nFAIL execution: MODEL NOT IMPLEMENTED\nNo generic substitution permitted.')
        self.pages['3D / CAD'].setPlainText(f'{representation(record)}\n{record.visual_status}\nSource: {record.visual_source or "UNKNOWN"}\nCAD: {record.cad_reference or "Not acquired"}\nRights: {record.cad_rights}\nNo OEM geometry claim.')
        self.pages['Datasheet / source'].setPlainText('\n'.join(x for x in (record.datasheet_reference or record.provenance.source_url_or_reference or record.provenance.source_name,
            'Retrieved: '+(record.provenance.retrieved_date or 'UNKNOWN'),'Revision: '+(record.provenance.revision_date or record.revision or 'UNKNOWN'),
            getattr(record,'verification',''),'Attachment slots: '+', '.join(getattr(record,'attachment_slots',[]) or ['see compatibility'])) if x))
        self.pages['Provenance'].setPlainText(record.provenance.model_dump_json(indent=2))
        self.feedback.setText(('INSTALLED' if current.id==record.component_id else 'Candidate')+' · '+(report.state if report else 'REFERENCE ONLY / MODEL NOT IMPLEMENTED')+' · '+representation(record))

    def install_selected(self):
        if self.owner.worker and self.owner.worker.isRunning():raise ValueError('Run active; installation is locked')
        record=self.records[self.selected_id]
        updated=install(self.owner.config,self.role,record,self.owner.catalog)
        self.owner.config=updated;self.owner.activate_configuration();self.owner.refresh();self.sync();self.populate()
        self.feedback.setText('INSTALLED · '+record.component_id+' · compiled successfully. Next Run uses this definition; recorded replay is unchanged until the new run.')
        self.owner.text.setPlainText('Installed '+record.component_id+'\nConfiguration: '+updated.configuration_hash+'\nScientific fingerprint: '+updated.scientific_fingerprint+'\nVisual binding: '+json.dumps(visual_bindings(updated)[self.role]))

    def import_record(self):
        path,_=QFileDialog.getOpenFileName(self,'Import source-backed reference component','','JSON (*.json)')
        if path:
            record=import_component(path,self.records);self.records[record.component_id]=record
            self.category=record.component_type;self.selected_id=record.component_id;self.populate()
            self.feedback.setText('Imported as reference only: '+record.component_id)
