"""Docked catalog/comparison; shares definitions and transactions with workspace."""
from PySide6.QtCore import Qt,QSize,QTimer
from PySide6.QtGui import QIcon,QColor
from PySide6.QtWidgets import (QWidget,QVBoxLayout,QHBoxLayout,QSplitter,QListWidget,QListWidgetItem,
    QLabel,QLineEdit,QComboBox,QCheckBox,QPushButton,QTableWidget,QTableWidgetItem,QHeaderView,QAbstractItemView)
from .product_assets import (preview,short_name,key_values,is_real,is_edited_real,real_preview,record_preview,real_product_records,
    real_product_records_or_empty,real_library_error,visual_label,parameter_status)
from marine_sat_sim.application.component_extension import interface_notes
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.components.bench import compatibility, LABELS
from .workstation import FlowLayout
from .replacement_capability import binding_state, capability, executable, target_for_candidate
from .component_workflow import Context, evaluate
from functools import lru_cache


@lru_cache(maxsize=1)
def library_totals():
    """A/B/C/D counts of the real library; an unreadable library gives None counts (never a silent exception in refresh, A4-10)."""
    from marine_sat_sim.application.component_extension import library_summary
    try:
        return library_summary(real_product_records()[0])['counts']
    except Exception:
        return {c: None for c in 'ABCD'}


def _badge(text,colour):
    return f'<span style="background:{colour};color:#ffffff;padding:1px 4px;border-radius:3px;font-weight:600">&nbsp;{text}&nbsp;</span>'


def definition_card_html(d,result,installed):
    """Product card for a catalog definition (real model-bound, synthetic or user)."""
    notes=''
    if d.provenance.origin=='USER PROVIDED':
        # USER PROVIDED first: an operator-edited copy of a real product is not REAL-WORLD VERIFIED (A4-01).
        kind=_badge('USER PROVIDED','#8a6a2a');head=d.name;specs=key_values(d);geometry=visual_label(d)+' (no OEM CAD)';source=d.provenance.source
        if is_edited_real(d):
            notes=(f'<br><span style="color:#ffbb70">Operator-edited copy of {short_name(d)}: parameter provenance reset by the catalog service '
                   '(core limitation) — datasheet / derived provenance of the unchanged parameters is not retained.</span>')
    elif is_real(d):
        kind=_badge('REAL-WORLD VERIFIED','#2f7d4f')+' '+_badge('MODEL-BOUND','#2f6f9a')
        active=[p for p in d.parameter_set.parameters if p.effect=='PHYSICS-ACTIVE']
        shown=[p for p in d.parameter_set.parameters if p.effect!='PHYSICS-ACTIVE' and p.key!='mechanical_interface_status'][:5]
        tag={'DERIVED':' <span style="color:#ffd27f">(DERIVED)</span>','MODEL SETTING':' <span style="color:#ffd27f">(MODEL SETTING)</span>'}
        specs='<br>'.join([f'<b>{p.key} = {p.value:g} {p.unit}</b> (drives model)'+tag.get(parameter_status(p),' (datasheet)') for p in active]
                          +[f'{p.description.split(" · ")[0]}: {p.value} {p.unit}' for p in shown])
        head=f'<b>{d.manufacturer}</b> · {d.model_number}'+(f' · {d.part_number}' if d.part_number else '')
        geometry=visual_label(d)+' (no OEM CAD)'
        source=d.provenance.source_url_or_reference or ''
        notes=''.join(f'<br><span style="color:#ffbb70">{line}</span>' for line in interface_notes(d))
    else:
        kind=_badge('SYNTHETIC / RESEARCH VARIANT','#5d6b75')
        head=short_name(d)+' · <i>not a commercial product</i>';specs=key_values(d);geometry='GENERIC VISUAL';source='Original mathematical fixture'
    state=LABELS[result.state] if executable(d) else capability(d)
    return (f'{kind} {_badge("INSTALLED","#3f8f5f") if installed else ""}<br>{head}<br>'
            f'<span style="color:#9fc3d6">Compatibility:</span> {state} · <span style="color:#9fc3d6">Binding:</span> '
            f'{binding_state(d)} (drive_design.capability) · <span style="color:#9fc3d6">Geometry:</span> {geometry}'
            f'<br>{specs}{notes}<br><span style="color:#7f9aa8">{source}</span>')


def why_not_installable(info):
    """Exact, itemised explanation for a reference-only / partially verified product."""
    lines=[]
    if info.get('missing'):
        lines.append('<b>Missing executable parameters:</b>'+''.join(f'<br>&nbsp;– {k}' for k in info['missing']))
    if info.get('range_violations'):
        lines.append('<b>Outside the executable model range (protected binding contract):</b>'+''.join(f'<br>&nbsp;– {v}' for v in info['range_violations']))
    if info.get('derived'):
        lines.append('<b>Derived (not manufacturer-stated):</b> '+', '.join(info['derived']))
    if not info.get('missing') and not info.get('range_violations'):
        lines.append('<b>Reason:</b> '+info['reason'])
    block=capability_html(info)
    if block:lines.append(block)
    return '<br>'.join(lines)


def capability_html(info):
    """THE capability state of the product (drive_design.capability — DRIVE DESIGN reads the same function), its reasons and the
    per-field provenance; the A/B/C/D class above is the catalog install path only (gap G-030)."""
    cap=info.get('capability')
    if not cap:return ''
    from marine_sat_sim.drive_design.capability import field_line
    text=f'<b>Capability (one rule, same in DRIVE DESIGN):</b> {cap["state"]}'+''.join(f'<br>&nbsp;– {r}' for r in cap['reasons'])
    catalog=(cap.get('paths') or {}).get('catalog') or {}
    if catalog.get('numerical_limit') or catalog.get('fixture_brackets'):
        if catalog.get('numerical_limit'):text+='<br>&nbsp;– catalog range, numerical part (τe = L/R ≥ dt): '+', '.join(catalog['numerical_limit'])
        if catalog.get('fixture_brackets'):text+='<br>&nbsp;– catalog range, fixture brackets (not physics): '+', '.join(catalog['fixture_brackets'])
    if cap.get('fields'):text+='<br><span style="color:#9fc3d6">Provenance:</span> '+field_line(cap)
    return text


def reference_card_html(record,info):
    colour={'B':'#9a6b1f','C':'#7a5a1f','D':'#6b4a4a'}.get(info['cls'],'#7a5a1f')
    specs=[(getattr(p,'label','') or k,p.value,p.unit) for k,p in record.parameters.items() if p.value is not None][:6]
    geometry=getattr(record,'binding_class',None) or record.visual_status
    verified=info.get('inputs') or {}
    have=', '.join(f"{k} ({e['status'].lower()})" for k,e in verified.items())
    return (f'{_badge("REAL-WORLD VERIFIED","#2f7d4f")} {_badge(info["label"],colour)} {_badge("NOT INSTALLABLE","#7a3a3a")}<br>'
            f'<b>{record.manufacturer}</b> · {record.model}'+(f' · {record.part_number}' if record.part_number else '')+(f' · family {record.family}' if record.family else '')+'<br>'
            f'<span style="color:#9fc3d6">Compatibility:</span> not checked (no executable binding) · <span style="color:#9fc3d6">Binding:</span> REFERENCE ONLY'
            f' · <span style="color:#9fc3d6">Geometry:</span> {geometry} (no OEM CAD)<br>'
            +'<br>'.join(f'{label}: {value} {unit}' for label,value,unit in specs)
            +(f'<br><span style="color:#9fe0b5">Executable inputs available: {have}</span>' if have else '')
            +f'<br><span style="color:#ffbb70">{why_not_installable(info)}</span><br><span style="color:#7f9aa8">{record.provenance.source_url_or_reference} · retrieved {record.provenance.retrieved_date}</span>')


class ComparisonPane(QWidget):
    def __init__(self,workspace):
        super().__init__();self.workspace=workspace;self.candidate=None;self.instance_id=None
        layout=QVBoxLayout(self);layout.setContentsMargins(6,4,6,4);layout.setSpacing(4)
        self.title=QLabel('Component comparison');self.title.setStyleSheet('font-weight:600')
        heading=QHBoxLayout();heading.addWidget(self.title,1)
        self.undo_button=QPushButton('Undo last');self.redo_button=QPushButton('Redo last')
        for button in (self.undo_button,self.redo_button):
            button.setToolTip('Reverse/reapply the latest component or installation change; not a multi-level project history')
            button.clicked.connect(lambda:workspace.safe(self.reverse_latest));heading.addWidget(button)
        layout.addLayout(heading)
        heads=QHBoxLayout();self.heads=[]
        for caption in ('INSTALLED','CANDIDATE'):
            box=QWidget();column=QVBoxLayout(box);column.setContentsMargins(0,0,0,0);column.setSpacing(2)
            label=QLabel(caption);label.setStyleSheet('color:#80a9c2;font-size:10px');column.addWidget(label)
            art=QLabel();column.addWidget(art);name=QLabel();name.setWordWrap(True);column.addWidget(name)
            self.heads.append((art,name));heads.addWidget(box,1)
        layout.addLayout(heads)
        self.reference=None
        self.card=QLabel();self.card.setObjectName('productCard');self.card.setWordWrap(True);self.card.setTextFormat(Qt.TextFormat.RichText)
        self.card.setStyleSheet('QLabel#productCard {background:#14232d;border:1px solid #2f5568;border-radius:4px;padding:5px;font-size:10px;}')
        layout.addWidget(self.card)
        self.table=QTableWidget(0,5);self.table.setHorizontalHeaderLabels(['Parameter','Installed','Candidate','Unit','Δ'])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers);self.table.verticalHeader().hide()
        self.table.setMinimumHeight(80);self.table.setStyleSheet('QTableWidget {font-size:10px;} QHeaderView::section {font-size:10px;padding:2px;}')
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.verticalHeader().setDefaultSectionSize(20);layout.addWidget(self.table,1)
        self.reason=QLabel('Select an alternative');self.reason.setWordWrap(True);self.reason.setMaximumHeight(45);layout.addWidget(self.reason)
        self.state_label=QLabel('');self.state_label.setObjectName('workflowState');self.state_label.setWordWrap(True)
        self.state_label.setStyleSheet('QLabel#workflowState {background:#0f1c25;border:1px solid #2f5568;border-radius:3px;padding:3px;font-size:10px;color:#cfe3ee;}')
        layout.addWidget(self.state_label)
        self.check=QPushButton('CHECK COMPATIBILITY');self.check.clicked.connect(self.check_candidate);layout.addWidget(self.check)
        actions=QHBoxLayout();self.install=QPushButton('Install Component');self.install.setObjectName('primaryAction')
        self.install.clicked.connect(lambda:workspace.safe(self.install_candidate));actions.addWidget(self.install)
        self.cancel_button=QPushButton('Cancel / Rollback');self.cancel_button.clicked.connect(lambda:workspace.safe(self.cancel));actions.addWidget(self.cancel_button);layout.addLayout(actions)
        self.experiment=QPushButton('RUN INSTALLED / CANDIDATE EXPERIMENT')
        self.experiment.clicked.connect(lambda:workspace.safe(self.run_experiment));layout.addWidget(self.experiment)
    def check_candidate(self):
        from PySide6.QtWidgets import QMessageBox
        if self.reference is not None:
            record,info=self.reference
            QMessageBox.information(self,'Real product · model binding',f'{record.manufacturer} {record.model}\n\n{info["label"]}\n\n{info["reason"]}'
                +('\n\nVerified executable inputs: '+', '.join(f'{k} = {v:g}' for k,(v,_) in info['verified'].items()) if info['verified'] else ''));return
        if not executable(self.candidate):
            QMessageBox.information(self,'Component capability',capability(self.candidate));return
        a=assembly_for(self.workspace.current_project());i=a.instances[self.instance_id]
        r=compatibility(self.candidate,a.slots[i.slot_id]);notes=interface_notes(self.candidate)
        QMessageBox.information(self,'Compatibility checks',LABELS[r.state]+'\n\n'+'\n'.join(k+': '+LABELS[v] for k,v in r.checks.items())+'\n\n'+'\n'.join(r.reasons)
            +('\n\nINTERFACE STATUS (real product)\n'+'\n'.join(notes) if notes else ''))
    def run_experiment(self):
        self.workspace.compare_experiment(candidate=self.candidate)
        self.workspace.main.tabs.setCurrentWidget(self.workspace)
    def show_reference(self,instance_id,record,info):
        """Real product that cannot drive the executable model: full product card, install disabled."""
        self.instance_id=instance_id;self.candidate=None;self.reference=(record,info)
        a=assembly_for(self.workspace.current_project());installed=a.definitions[a.instances[instance_id].definition_id]
        self.title.setText('Real product · '+(record.manufacturer or '')+' '+record.model)
        (art0,name0),(art1,name1)=self.heads
        art0.setPixmap(preview(installed,125,50));name0.setText(short_name(installed)+'\n'+installed.id);name0.setStyleSheet('font-size:10px')
        art1.setPixmap(record_preview(record,125,50));name1.setText((record.manufacturer or '')+' '+record.model+'\n'+(record.part_number or 'part number not tied in source'));name1.setStyleSheet('font-size:10px')
        self.card.setText(reference_card_html(record,info))
        specs=[(getattr(p,'label','') or k,p.value,p.unit) for k,p in record.parameters.items() if p.value is not None]
        self.table.setRowCount(len(specs))
        for row,(label,value,unit) in enumerate(specs):
            for col,text in enumerate([label,'—',str(value),unit,'datasheet']):
                cell=QTableWidgetItem(text);cell.setToolTip(text);self.table.setItem(row,col,cell)
        self.reason.setText(info['label']+' · '+info['reason'][:220]);self.reason.setToolTip(info['reason'])
        self.reason.setStyleSheet('color:#ffbb70')
    def history_depth(self,a):
        depth=0;event=a.history[-1] if a.history else None;seen=set()
        by_id={record.id:record for record in a.history}
        while event and event.reason.startswith('Reversal of ') and event.id not in seen:
            seen.add(event.id);depth+=1;event=by_id.get(event.reason.removeprefix('Reversal of '))
        return depth
    def show_pair(self,instance_id,candidate):
        self.instance_id=instance_id;self.candidate=candidate;self.reference=None
        a=assembly_for(self.workspace.current_project());i=a.instances[instance_id];installed=a.definitions[i.definition_id]
        self.title.setText('Component comparison · '+instance_id)
        for (art,name),d in zip(self.heads,(installed,candidate)):
            art.setPixmap((real_preview if is_real(d) else preview)(d,125,50));name.setText(short_name(d)+'\n'+d.id);name.setStyleSheet('font-size:10px');name.setToolTip(d.id+'\n'+d.provenance.origin)
        left={p.key:p for p in installed.parameter_set.parameters};right={p.key:p for p in candidate.parameter_set.parameters}
        # A reference category has no installed peer in another family's slot.
        if installed.category != candidate.category:left={}
        keys=list(dict.fromkeys([*left,*right]))
        keys.sort(key=lambda key:0 if key in left and key in right and left[key].value!=right[key].value else 1)
        self.table.setRowCount(len(keys))
        for row,key in enumerate(keys):
            old=left.get(key);new=right.get(key);delta='—'
            if old and new and isinstance(old.value,(int,float)) and isinstance(new.value,(int,float)) and old.unit==new.unit:
                diff=new.value-old.value
                delta=f'{diff:+.3g}' if old.value==0 else f'{100*diff/abs(old.value):+.0f}%'
                if diff:delta+= ' ↑' if diff>0 else ' ↓'
            for col,text in enumerate([key,str(old.value) if old else 'N/A',str(new.value) if new else 'N/A',(new or old).unit,delta]):
                cell=QTableWidgetItem(text);cell.setToolTip(text)
                if col==4 and delta not in ('—','+0%'):cell.setForeground(QColor('#57bfff'))
                self.table.setItem(row,col,cell)
        result=compatibility(candidate,a.slots[i.slot_id])
        family=target_for_candidate(a,instance_id,candidate) if candidate.category not in a.slots[i.slot_id].allowed_categories else None
        shown=compatibility(candidate,a.slots[a.instances[family].slot_id]) if family else result
        self.card.setText(definition_card_html(candidate,shown,candidate.id==installed.id)+(f'<br><i>Target slot for install: {family}</i>' if family else ''))
        self.reason.setText(LABELS[result.state]+(' · Review CHECK COMPATIBILITY for all checks and limitations.' if result.state!='COMPATIBLE' else ' · Role / interfaces / parameters / model / limits checked'))
        self.reason.setStyleSheet('color:'+('#65d69a' if result.state=='COMPATIBLE' else '#ffbb70'))
        self.reason.setToolTip(capability(candidate)+'\n'+'\n'.join(result.reasons))
        if not executable(candidate):self.reason.setText(capability(candidate))
        return result
    def apply_decision(self,decision):
        """All enabled/disabled states come from the central workflow decision (with reasons)."""
        for name,widget in (('CHECK_COMPATIBILITY',self.check),('INSTALL',self.install),('UNDO_LAST',self.undo_button),
                            ('REDO_LAST',self.redo_button),('CANCEL_ROLLBACK',self.cancel_button),('RUN_EXPERIMENT',self.experiment)):
            enabled,reason=decision.controls[name];widget.setEnabled(enabled)
            widget.setToolTip(reason if enabled else 'Disabled: '+reason)
        colour={'INSTALL_READY':'#65d69a','MODEL_BOUND':'#65d69a','INSTALLED':'#65d69a','INSTALLING':'#57bfff','ERROR':'#ff7272',
                'INCOMPATIBLE':'#ff9a6a','REFERENCE_ONLY':'#ffbb70','CANCELLED':'#ffbb70'}.get(decision.state,'#cfe3ee')
        self.state_label.setText(f'<b>{decision.state}</b> · {decision.summary}');self.state_label.setToolTip(decision.summary)
        self.state_label.setStyleSheet('QLabel#workflowState {background:#0f1c25;border:1px solid #2f5568;border-radius:3px;padding:3px;font-size:10px;color:%s;}'%colour)
    def install_candidate(self):
        """Install the explicitly chosen candidate; independent of the hidden old tab's list / filter state (A4-06)."""
        candidate=self.candidate
        if candidate is None:raise ValueError('Select a candidate')
        self.workspace.main.select_component(self.instance_id)
        self.workspace.choose_candidate(candidate.id)
        self.workspace.replace_selected(candidate)
    def reverse_latest(self):
        self.workspace.reverse_last()
    def cancel(self):
        main=self.workspace.main
        if getattr(main,'installation',None) is not None and main.installation.active:
            main.installation.cancel();return
        a=assembly_for(self.workspace.current_project());i=a.instances[self.workspace.selected_id]
        catalog=getattr(main,'integrated_catalog',None)
        if catalog is not None:catalog.reference_id=None
        self.workspace.choose_candidate(i.definition_id)


SOURCES=('All sources','Installable now','Installed / model-bound','Real-world verified','Synthetic / research variants','Reference only','User provided')


class IntegratedCatalog(QWidget):
    def __init__(self,workspace):
        super().__init__();self.workspace=workspace;self.rebuilding=False;self.last_instance_id=None;self.reference_id=None
        self._cards_key=None;self._keep_category=False;self.outcome=None;self.outcome_text='';self.decision=None;self._pending_click=None
        layout=QVBoxLayout(self);layout.setContentsMargins(5,3,5,3);layout.setSpacing(4)
        split=QSplitter();layout.addWidget(split)
        catalog=QWidget();left=QVBoxLayout(catalog);left.setContentsMargins(0,0,0,0);left.setSpacing(4)
        filters=FlowLayout();self.search=QLineEdit();self.search.setMinimumWidth(180);self.search.setPlaceholderText('Search components…');filters.addWidget(self.search)
        self.manufacturer=QComboBox();self.manufacturer.addItems(list(SOURCES));self.manufacturer.setToolTip('Source: INSTALLABLE NOW (compatible executable candidates for the target), real-world verified products, model-bound entries, synthetic research variants, reference-only records');filters.addWidget(self.manufacturer)
        self.compatible=QCheckBox('Compatible only');self.compatible.setChecked(True);filters.addWidget(self.compatible)
        self.compatible.setToolTip('Hide executable candidates that fail the target-slot checks. Real-world reference products stay listed and are marked NOT INSTALLABLE.')
        self.images=QCheckBox('Images');self.images.setChecked(True);filters.addWidget(self.images)
        self.mode=QComboBox();self.mode.addItems(['Grid','List']);filters.addWidget(self.mode);left.addLayout(filters)
        self.availability=QComboBox();self.availability.addItems(['Installed + available','Installed','Available']);filters.addWidget(self.availability)
        self.availability.currentIndexChanged.connect(self.refresh)
        self.target=QComboBox();self.target.setToolTip('Installation target; AZ and EL motors are separate slots')
        filters.addWidget(self.target);self.target.currentIndexChanged.connect(self.select_target)
        self.pinned_id=None
        compare_bar=FlowLayout();left.addLayout(compare_bar)
        self.pin_button=QPushButton('Pin candidate A');self.pin_button.clicked.connect(self.pin_candidate);compare_bar.addWidget(self.pin_button)
        self.compare_candidates=QPushButton('Compare A / B');self.compare_candidates.setEnabled(False)
        self.compare_candidates.setToolTip('Disabled: pin a candidate A, then select a different candidate B.')
        self.compare_candidates.clicked.connect(self.compare_pair);compare_bar.addWidget(self.compare_candidates)
        self.pinned_label=QLabel('Select and pin a candidate, then select another.');self.pinned_label.setWordWrap(True);left.addWidget(self.pinned_label)
        self.summary=QLabel();self.summary.setObjectName('librarySummary');self.summary.setWordWrap(True)
        self.summary.setStyleSheet('QLabel#librarySummary {color:#9fc3d6;font-size:10px;}');left.addWidget(self.summary)
        body=QHBoxLayout();self.categories=QListWidget();self.categories.setFixedWidth(137)
        for text,data in [('All components',''),('Motors','MOTOR'),('Gearboxes','GEARBOX'),('Encoders','ENCODER'),('IMU / Inertial','IMU'),('Current sensors','CURRENT SENSOR'),('Antenna assemblies','ANTENNA'),('Mounts','MOUNT'),('Power / Drive','DRIVE'),('Controllers','CONTROLLER'),('Data loggers','DATA LOGGER'),('Custom components','USER'),('Wind sensors','WIND SENSOR'),('Inclinometers','INCLINOMETER')]:
            item=QListWidgetItem(text);item.setData(Qt.ItemDataRole.UserRole,data);self.categories.addItem(item)
        body.addWidget(self.categories);self.cards=QListWidget();self.cards.setResizeMode(QListWidget.ResizeMode.Adjust)
        self.cards.setMovement(QListWidget.Movement.Static);self.cards.setWordWrap(True);self.cards.setSpacing(4);body.addWidget(self.cards,1)
        left.addLayout(body,1);self.empty=QLabel();left.addWidget(self.empty)
        self.comparison=ComparisonPane(workspace);self.comparison.setMinimumWidth(340)
        # The comparison pane scrolls, so the catalog dock keeps a small minimum height (~200 px) and the
        # user can drag the bottom panel down instead of the pane's natural ~580 px dictating the layout.
        from PySide6.QtWidgets import QScrollArea
        self.comparison_scroll=QScrollArea();self.comparison_scroll.setWidgetResizable(True);self.comparison_scroll.setWidget(self.comparison)
        self.comparison_scroll.setMinimumWidth(352);self.comparison_scroll.setMinimumHeight(120);self.comparison_scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        self.categories.setMinimumHeight(60);self.cards.setMinimumHeight(60)
        split.addWidget(catalog);split.addWidget(self.comparison_scroll);split.setSizes([1000,370]);split.setStretchFactor(0,3);split.setStretchFactor(1,1)
        self.cards.currentItemChanged.connect(self.select_card)
        self._mouse_down=False;self._rebuild_pending=False;self.cards.viewport().installEventFilter(self)
        self.search.textChanged.connect(self.refresh);self.manufacturer.currentIndexChanged.connect(self.refresh)
        self.compatible.toggled.connect(self.refresh);self.images.toggled.connect(self.refresh);self.mode.currentIndexChanged.connect(self.refresh)
        self.categories.currentItemChanged.connect(self.select_category)
        workspace.view_changed.connect(self.refresh);self.categories.setCurrentRow(0);self.refresh()
    def select_card(self,item,*args):
        """Card selection by the user. The card list is never rebuilt inside the mouse event that
        changed the selection (that left a stale pressed index and selected whatever card ended up
        under the cursor); the workflow update runs on the next event-loop pass."""
        if item is None or self.rebuilding:return
        key=str(item.data(Qt.ItemDataRole.UserRole));self._pending_click=key
        self.outcome=None
        QTimer.singleShot(0,lambda:self._apply_card(key))
    def _apply_card(self,key):
        if self._pending_click!=key:return
        self._pending_click=None;w=self.workspace
        if key.startswith('ref:'):
            records,infos=real_product_records_or_empty();ref=key[4:]
            if ref not in records:return
            self.reference_id=ref;self.sync_controls();return
        if key not in w.catalog.definitions:return
        self.reference_id=None
        target=target_for_candidate(assembly_for(w.current_project()),w.selected_id,w.catalog.definitions[key])
        if target and target!=w.selected_id:
            self._keep_category=True          # a card click in 'All components' keeps the All view
            w.main.select_component(target);w.select(target)
        w.choose_candidate(key)
    def eventFilter(self,obj,event):
        """The card list is never rebuilt between mouse press and release (a rebuilt list under a
        held button selects whatever card lands under the cursor)."""
        from PySide6.QtCore import QEvent
        if obj is self.cards.viewport():
            if event.type()==QEvent.Type.MouseButtonPress:self._mouse_down=True
            elif event.type()==QEvent.Type.MouseButtonRelease:
                self._mouse_down=False
                if self._rebuild_pending:QTimer.singleShot(0,self.refresh)
        return super().eventFilter(obj,event)
    def open_for(self,instance_id):
        """CHANGE COMPONENT: the catalog shows the target's own family with the INSTALLABLE NOW filter."""
        w=self.workspace;a=assembly_for(w.current_project())
        if instance_id not in a.instances:return
        w.main.select_component(instance_id);w.select(instance_id)
        category=a.definitions[a.instances[instance_id].definition_id].category
        self.search.clear();self.availability.setCurrentIndex(0);self.compatible.setChecked(True)
        self.manufacturer.setCurrentText('Installable now')
        row=next((n for n in range(self.categories.count()) if self.categories.item(n).data(Qt.ItemDataRole.UserRole)==category),0)
        self.categories.setCurrentRow(row);self.refresh()
    def note_outcome(self,outcome,text=''):
        """Installation transaction outcome (INSTALLED / CANCELLED / ERROR) for the status line."""
        self.outcome=outcome;self.outcome_text=text;self.sync_controls()
    def state_name(self):
        return self.decision.state if self.decision else 'NO_SELECTION'
    def sync_controls(self):
        """Re-evaluate the central workflow state without rebuilding the card list."""
        if self.rebuilding:return
        self.rebuilding=True
        try:self._sync()
        finally:self.rebuilding=False
    def _sync(self):
        w=self.workspace;main=w.main;a=assembly_for(w.current_project());i=a.instances[w.selected_id];slot=a.slots[i.slot_id]
        records,infos=real_product_records_or_empty();installed=a.definitions[i.definition_id]
        context=Context(target_id=i.id,target_category=installed.category,installed_id=i.definition_id)
        if self.reference_id and self.reference_id in records:
            record,info=records[self.reference_id],infos[self.reference_id]
            self.comparison.show_reference(i.id,record,info)
            context.reference=True;context.reference_label=info['label']
            context.reference_missing=tuple(info.get('missing',()))+tuple(v.split(' outside')[0] for v in info.get('range_violations',()))
            selected_key='ref:'+self.reference_id
        else:
            candidate=w.catalog.definitions.get(w.candidate_id,installed)
            result=self.comparison.show_pair(i.id,candidate)
            context.candidate_id=candidate.id;context.candidate_executable=executable(candidate);context.candidate_real=is_real(candidate)
            context.capability=capability(candidate);context.compatibility=result.state;context.compatibility_reasons=tuple(result.reasons)
            selected_key=candidate.id
        installation=getattr(main,'installation',None)
        context.installing=bool(installation is not None and installation.active)
        busy=bool(main.busy_reason()) if hasattr(main,'busy_reason') else False
        context.busy=busy;context.locked=bool(main.locked) or busy
        context.lock_reason='Installation is locked while simulation / replay is running.' if (main.locked or busy) else ''
        context.read_only=w.current_project() is not main.project
        depth=self.comparison.history_depth(a);editable=bool(a.history) and not context.locked and not context.read_only
        context.can_undo=editable and depth%2==0;context.can_redo=editable and depth%2==1
        context.pinned_id=self.pinned_id if self.pinned_id in w.catalog.definitions else None
        context.dirty=bool(getattr(main,'dirty',True));context.outcome=self.outcome;context.outcome_text=self.outcome_text
        self.decision=decision=evaluate(context)
        self.comparison.apply_decision(decision)
        for name,widget in (('PIN_CANDIDATE_A',self.pin_button),('COMPARE_AB',self.compare_candidates)):
            enabled,reason=decision.controls[name];widget.setEnabled(enabled);widget.setToolTip(reason if enabled else 'Disabled: '+reason)
        for n in range(self.cards.count()):
            item=self.cards.item(n)
            if str(item.data(Qt.ItemDataRole.UserRole))==selected_key:
                if self.cards.currentItem() is not item:self.cards.setCurrentItem(item)
                break
        save=getattr(main,'actions',{}).get('Save')
        if save is not None:
            enabled,reason=decision.controls['SAVE_CONFIGURATION'];save.setToolTip(reason if enabled else 'Disabled: '+reason)
    def select_target(self,*args):
        if not self.rebuilding and self.target.currentData():
            key=self.target.currentData();self.workspace.main.select_component(key);self.workspace.select(key)
    def select_category(self,*args):
        if self.rebuilding:return
        category=self.categories.currentItem().data(Qt.ItemDataRole.UserRole)
        w=self.workspace;a=assembly_for(w.current_project())
        definition=next((d for d in w.catalog.definitions.values() if d.category==category),None)
        target=target_for_candidate(a,w.selected_id,definition) if definition else None
        if target and target!=w.selected_id:w.main.select_component(target);w.select(target)
        self.refresh()
    def pin_candidate(self):
        self.pinned_id=self.workspace.candidate_id
        d=self.workspace.catalog.definitions[self.pinned_id]
        self.pinned_label.setText('A: '+short_name(d)+' · '+d.id);self.refresh()
    def compare_pair(self):
        from PySide6.QtWidgets import QDialog,QDialogButtonBox
        from .components import parameter_table
        catalog=self.workspace.catalog.definitions
        if self.pinned_id not in catalog or self.workspace.candidate_id not in catalog:return
        a=catalog[self.pinned_id];b=catalog[self.workspace.candidate_id]
        dialog=QDialog(self);dialog.setWindowTitle('Candidate A / B · read-only');dialog.resize(900,560)
        layout=QVBoxLayout(dialog)
        title=QLabel('A: '+a.name+'\nB: '+b.name+'\nComparison does not install either candidate or imply physical validation.');title.setWordWrap(True);layout.addWidget(title)
        table=parameter_table(a,b);table.setHorizontalHeaderLabels(['Parameter','Candidate A','Candidate B','Unit / effect','Source']);table.resizeColumnsToContents();layout.addWidget(table)
        close=QDialogButtonBox(QDialogButtonBox.StandardButton.Close);close.rejected.connect(dialog.reject);layout.addWidget(close);dialog.exec()
    def refresh(self,*args):
        if self.rebuilding:return
        self.rebuilding=True
        try:
            w=self.workspace;a=assembly_for(w.current_project());i=a.instances[w.selected_id];slot=a.slots[i.slot_id]
            targets=[('Target: '+instance.id,instance.id) for instance in a.instances.values() if executable(a.definitions[instance.definition_id])]
            if [(self.target.itemText(n),self.target.itemData(n)) for n in range(self.target.count())]!=targets:
                self.target.clear()
                for text,data in targets:self.target.addItem(text,data)
            if self.target.currentData()!=i.id:self.target.setCurrentIndex(self.target.findData(i.id))
            records,infos=real_product_records_or_empty()
            if w.candidate_id!=getattr(self,'_last_candidate',None):
                self._last_candidate=w.candidate_id;self.reference_id=None;self.outcome=None
            manufacturers=sorted({d.manufacturer for d in w.catalog.definitions.values() if d.manufacturer}|{r.manufacturer for r in records.values() if r.manufacturer})
            choices=[*SOURCES,*manufacturers]
            if [self.manufacturer.itemText(n) for n in range(self.manufacturer.count())]!=choices:
                previous=self.manufacturer.currentText();self.manufacturer.blockSignals(True)
                self.manufacturer.clear();self.manufacturer.addItems(choices);self.manufacturer.setCurrentText(previous if previous in choices else SOURCES[0]);self.manufacturer.blockSignals(False)
            if self.last_instance_id!=i.id:
                self.last_instance_id=i.id;self.reference_id=None;self.outcome=None
                if self._keep_category:self._keep_category=False
                else:
                    installed_category=a.definitions[i.definition_id].category
                    row=next((n for n in range(self.categories.count()) if self.categories.item(n).data(Qt.ItemDataRole.UserRole)==installed_category),0)
                    self.categories.setCurrentRow(row)
            category=self.categories.currentItem().data(Qt.ItemDataRole.UserRole) if self.categories.currentItem() else ''
            grid=self.mode.currentText()=='Grid';show=self.images.isChecked()
            specs=[]   # display order: installed, real model-bound, real reference, synthetic; rebuilt only when this content changes
            source=self.manufacturer.currentText();query=self.search.text().lower().split()
            counts=dict(bound=0,real_ref=0,synthetic=0,real_bound=0)
            for d in w.catalog.search(''):
                text=' '.join([d.name,d.id,d.category,d.manufacturer or '',d.model_number or '',d.part_number or '',*d.tags]).lower()
                if query and not all(q in text for q in query):continue
                # In 'All components' a candidate is judged against the slot of its own family (target_for_candidate),
                # so model-bound gearboxes/encoders stay visible while a motor is the current target.
                family=target_for_candidate(a,i.id,d) if d.category not in slot.allowed_categories else i.id
                result=compatibility(d,a.slots[a.instances[family].slot_id] if family else slot);real=is_real(d)
                if category=='USER' and d.provenance.origin!='USER PROVIDED':continue
                if category and category!='USER' and d.category!=category:continue
                if self.compatible.isChecked() and executable(d) and result.state not in ('COMPATIBLE','CONDITIONALLY COMPATIBLE'):continue
                if source=='Installed / model-bound' and not executable(d):continue
                if source=='Installable now' and not (executable(d) and result.state in ('COMPATIBLE','CONDITIONALLY COMPATIBLE')):continue
                if source=='Real-world verified' and not real:continue
                if source=='Synthetic / research variants' and d.provenance.origin!='SYNTHETIC':continue
                if source=='Reference only' and executable(d):continue
                if source=='User provided' and d.provenance.origin!='USER PROVIDED':continue
                if source not in SOURCES and d.manufacturer!=source:continue
                installed=d.id==i.definition_id
                if self.availability.currentIndex()==1 and not installed:continue
                if self.availability.currentIndex()==2 and installed:continue
                label=LABELS[result.state] if executable(d) else capability(d)
                badge='REAL · MODEL-BOUND' if real else ('SYNTHETIC / RESEARCH' if d.provenance.origin=='SYNTHETIC' else d.provenance.origin)
                title=(d.manufacturer+' '+(d.model_number or '')) if real else short_name(d)
                text=badge+'\n'+title+'\n'+key_values(d)+'\n'+('● INSTALLED · ' if installed else '')+label
                tip=d.id+'\n'+d.provenance.origin+'\n'+'\n'.join(result.reasons)
                colour='#67d69b' if installed else ('#9fe0b5' if real else None)
                specs.append((0 if installed else 1 if real else 3,len(specs),text,d.id,tip,colour,('real' if real else 'def',d.id)))
                if executable(d) and result.state in ('COMPATIBLE','CONDITIONALLY COMPATIBLE'):counts['bound']+=1
                if real:counts['real_bound']+=1
                elif d.provenance.origin=='SYNTHETIC':counts['synthetic']+=1
            bound_ids={d.id[5:] for d in w.catalog.definitions.values() if is_real(d)}
            if category!='USER' and self.availability.currentIndex()!=1 and source in ('All sources','Real-world verified','Reference only',*manufacturers):
                for key,r in sorted(records.items(),key=lambda kv:(kv[1].manufacturer or '',kv[1].model)):
                    if key in bound_ids:continue
                    if category and r.component_type!=category:continue
                    if source in manufacturers and r.manufacturer!=source:continue
                    text=' '.join([r.display_name,r.model,r.family or '',r.manufacturer or '',r.part_number or '',key,r.component_type]).lower()
                    if query and not all(q in text for q in query):continue
                    info=infos[key]
                    text='REAL · '+info['label'].split(' · ')[1]+'\n'+(r.manufacturer or '')+' '+r.model+'\n'+(r.family or r.component_type)+'\nREFERENCE · NOT INSTALLABLE · '+info['label'][0]
                    specs.append((2,len(specs),text,'ref:'+key,'REFERENCE ONLY · NOT INSTALLABLE\n'+info['reason'],'#e0c48a',('ref',key)));counts['real_ref']+=1
            specs.sort(key=lambda e:e[:2]);key=(show,grid,tuple((e[2],e[3],e[5]) for e in specs))
            if key!=self._cards_key:
                if self._mouse_down:
                    self._rebuild_pending=True;self._sync();return                # rebuild after the mouse button is released
                self._rebuild_pending=False;self._cards_key=key;self.cards.clear()
                self.cards.setViewMode(QListWidget.ViewMode.IconMode if grid else QListWidget.ViewMode.ListMode)
                self.cards.setIconSize(QSize(170,84) if show else QSize(0,0));self.cards.setGridSize(QSize(196,214 if show else 124) if grid else QSize())
                for _,_,text,data,tip,colour,(kind,ident) in specs:
                    item=QListWidgetItem(text);item.setData(Qt.ItemDataRole.UserRole,data);item.setToolTip(tip)
                    if show:
                        if kind=='ref':item.setIcon(QIcon(record_preview(records[ident],170,84)))
                        else:
                            d=w.catalog.definitions[ident];item.setIcon(QIcon((real_preview if kind=='real' else preview)(d,170,84)))
                    if colour:item.setForeground(QColor(colour))
                    self.cards.addItem(item)
            self.empty.setText('No matching components · adjust category/source/compatibility filters' if not self.cards.count() else
                f'{counts["bound"]} compatible model-bound ({counts["real_bound"]} real) · {counts["real_ref"]} real-world reference (not installable) · '
                f'{counts["synthetic"]} synthetic research variants · target {i.id} · previews are REPRESENTATIVE')
            lib=library_totals();synthetic=sum(1 for d in w.catalog.definitions.values() if d.provenance.origin=='SYNTHETIC')
            error=real_library_error()
            if error or lib['A'] is None:
                self.summary.setText(f'LIBRARY · real library unavailable: {error or "evidence files unreadable"} · SYNTHETIC / RESEARCH {synthetic}')
                self.summary.setToolTip('The real-product evidence files could not be loaded; only synthetic research variants are listed. Technical details: File → Open Log.')
            else:
                self.summary.setText(f'LIBRARY · REAL MODEL-BOUND {lib["A"]} · REAL PARTIALLY VERIFIED {lib["B"]} · REAL REFERENCE {lib["C"]} · UNSUPPORTED FAMILY {lib["D"]} · SYNTHETIC / RESEARCH {synthetic}')
                self.summary.setToolTip('')
            self._sync()
        finally:self.rebuilding=False
