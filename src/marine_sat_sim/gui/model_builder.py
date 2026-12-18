"""Graphics View editor backed by the serializable model graph, not a mockup."""
import uuid
from PySide6.QtCore import Qt,QRectF,Signal,QPointF
from PySide6.QtGui import QColor,QPen,QPainterPath,QBrush,QPainter,QFont
from PySide6.QtWidgets import (QGraphicsView,QGraphicsScene,QGraphicsRectItem,QGraphicsTextItem,
    QGraphicsItem,QGraphicsEllipseItem,QGraphicsPixmapItem,QMenu,QInputDialog)
from marine_sat_sim.application.project import REGISTRY,ComponentInstance,Connection
from marine_sat_sim.application.diagram import layout_positions,orthogonal_route
from .icons import pixmap


class Node(QGraphicsRectItem):
    def __init__(self,component,view):
        super().__init__(0,0,256,144)
        self.component=component; self.view=view; self.ports={}; self.labels=[]
        self.setFlags(QGraphicsItem.GraphicsItemFlag.ItemIsMovable|QGraphicsItem.GraphicsItemFlag.ItemIsSelectable|
                      QGraphicsItem.GraphicsItemFlag.ItemSendsGeometryChanges)
        self.setBrush(QColor('#182b3d')); self.setPen(QPen(QColor('#38536a'),1.5))
        self.setPos(*component.position)
        label=QGraphicsTextItem(component.label,self); label.setDefaultTextColor(QColor('#e4edf7')); label.setPos(22,12)
        sub=QGraphicsTextItem(REGISTRY[component.type].category.upper(),self); sub.setDefaultTextColor(QColor('#829bb2')); sub.setPos(22,42)
        status=QGraphicsTextItem('SYNTHETIC / fixed adapter',self); status.setDefaultTextColor(QColor('#cba66b')); status.setPos(22,108)
        self.labels=[label,sub,status]
        if project_assembly:=getattr(view.project,'engineering',None):
            installed=project_assembly.instances.get(component.id)
            if installed:
                definition=project_assembly.definitions[installed.definition_id]
                sub.setPlainText(definition.name.replace('GENERIC / SYNTHETIC — ','')[:30])
                sub.setToolTip(definition.name+'\n'+definition.id)
                status.setPlainText(definition.provenance.origin+' / component-bound')
        label.setFont(QFont('Segoe UI',12,QFont.Weight.DemiBold));sub.setFont(QFont('Segoe UI',9));status.setFont(QFont('Segoe UI',9))
        self.icon=QGraphicsPixmapItem(pixmap(REGISTRY[component.type].category,kind=component.type),self);self.icon.setPos(220,76)
        definition=REGISTRY[component.type]
        for direction in ['in','out']:
            ports=[p for p in definition.ports if p.direction==direction]
            for i,p in enumerate(ports):
                item=QGraphicsEllipseItem(-5,-5,10,10,self) if direction=='in' else QGraphicsRectItem(-5,-5,10,10,self)
                item.setPos(0 if direction=='in' else 256,32+i*24)
                item.setBrush(QColor('#65b6ce')); item.setPen(QPen(Qt.PenStyle.NoPen))
                item.setToolTip(f'{direction}: {p.name} [{p.signal_type}] — right-click node to connect')
                self.ports[p.name]=item
    def itemChange(self,change,value):
        if change==QGraphicsItem.GraphicsItemChange.ItemPositionHasChanged and hasattr(self,'view'):
            self.component.position=(self.pos().x(),self.pos().y())
            self.view.update_edges(); self.view.changed.emit()
        if change==QGraphicsItem.GraphicsItemChange.ItemSelectedHasChanged:
            self.setPen(QPen(QColor('#64c3dd' if value else '#38536a'),2 if value else 1))
        return super().itemChange(change,value)


class ModelBuilder(QGraphicsView):
    selected=Signal(object)
    changed=Signal()
    error=Signal(str)
    def __init__(self,project):
        super().__init__(); self.project=project; self.nodes={}; self.lines=[]; self.loading=False
        self.setScene(QGraphicsScene(self)); self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setDragMode(QGraphicsView.DragMode.RubberBandDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.scene().selectionChanged.connect(self.selection_changed)
        self.rebuild()
    def rebuild(self):
        self.loading=True; self.nodes={}; self.lines=[]; self.scene().clear()
        for c in self.project.graph.components:
            item=Node(c,self); self.nodes[c.id]=item; self.scene().addItem(item)
        self.loading=False; self.update_edges(); self.scene().setSceneRect(self.scene().itemsBoundingRect().adjusted(-120,-120,120,120))
    def auto_layout(self):
        if not self.isEnabled():return
        self.loading=True
        for key,pos in layout_positions(self.project.graph.components).items():self.nodes[key].setPos(*pos)
        self.loading=False;self.update_edges();self.fit();self.changed.emit()
    def update_edges(self):
        if self.loading: return
        for item in self.lines: self.scene().removeItem(item)
        self.lines=[]
        rectangles=[(n.pos().x(),n.pos().y(),256,144) for n in self.nodes.values()]
        self.routes=[]
        for e in self.project.graph.connections:
            if e.source not in self.nodes or e.target not in self.nodes: continue
            a=self.nodes[e.source].ports[e.source_port].scenePos(); b=self.nodes[e.target].ports[e.target_port].scenePos()
            points=orthogonal_route((a.x(),a.y()),(b.x(),b.y()),rectangles)
            if not points:continue
            self.routes.append(points);path=QPainterPath(QPointF(*points[0]))
            for point in points[1:]:path.lineTo(QPointF(*point))
            kind=next(p.signal_type for p in REGISTRY[self.nodes[e.source].component.type].ports if p.name==e.source_port)
            style=Qt.PenStyle.DashLine if kind in ('measurement','target','command') else Qt.PenStyle.SolidLine
            item=self.scene().addPath(path,QPen(QColor('#ad9474' if style==Qt.PenStyle.DashLine else '#648599'),1.7,style));item.setToolTip(f'{kind}: {e.source} → {e.target}');item.setZValue(-1);self.lines.append(item)
    def selection_changed(self):
        items=[i for i in self.scene().selectedItems() if isinstance(i,Node)]
        if items: self.selected.emit(items[0].component)
    def fit(self):
        bounds=self.scene().itemsBoundingRect().adjusted(-30,-30,30,30)
        self.scene().setSceneRect(bounds);self.fitInView(bounds,Qt.AspectRatioMode.KeepAspectRatio)
    def wheelEvent(self,event):
        scale=1.15 if event.angleDelta().y()>0 else 1/1.15
        if .12<self.transform().m11()*scale<4: self.scale(scale,scale)
    def drawBackground(self,painter,rect):
        painter.fillRect(rect,QColor('#101c29')); painter.setPen(QPen(QColor('#203040'),.5))
        for x in range(int(rect.left())//25*25,int(rect.right())+25,25): painter.drawLine(x,int(rect.top()),x,int(rect.bottom()))
        for y in range(int(rect.top())//25*25,int(rect.bottom())+25,25): painter.drawLine(int(rect.left()),y,int(rect.right()),y)
    def keyPressEvent(self,event):
        if event.key()==Qt.Key.Key_Delete:
            for item in self.scene().selectedItems():
                if isinstance(item,Node): self.project.graph.remove(item.component.id)
            self.rebuild(); self.update_edges(); self.changed.emit()
        elif event.key()==Qt.Key.Key_Space: self.setDragMode(QGraphicsView.DragMode.ScrollHandDrag)
        elif event.key()==Qt.Key.Key_F: self.fit()
        else: super().keyPressEvent(event)
    def keyReleaseEvent(self,event):
        if event.key()==Qt.Key.Key_Space: self.setDragMode(QGraphicsView.DragMode.RubberBandDrag)
        else: super().keyReleaseEvent(event)
    def add_component(self,key):
        definition=REGISTRY[key]
        if not definition.available: self.error.emit(f'{definition.name}: unavailable in Milestone 0.4'); return
        point=self.mapToScene(self.viewport().rect().center())
        self.project.graph.components.append(ComponentInstance(id=uuid.uuid4().hex[:12],type=key,label=definition.name,
            parameters={p.name:p.value for p in definition.parameters},position=(point.x(),point.y())))
        self.rebuild(); self.update_edges(); self.changed.emit()
    def contextMenuEvent(self,event):
        item=self.itemAt(event.pos())
        while item is not None and not isinstance(item,Node): item=item.parentItem()
        menu=QMenu(self); fit=menu.addAction('Fit model  [F]')
        connect=menu.addAction('Connect output…') if item else None
        disconnect=menu.addAction('Disconnect this component') if item else None
        selected=menu.exec(event.globalPos())
        if selected==fit: self.fit()
        elif item and selected==disconnect:
            self.project.graph.connections=[e for e in self.project.graph.connections if item.component.id not in (e.source,e.target)]
            self.update_edges(); self.changed.emit()
        elif item and selected==connect:
            ports=[p for p in REGISTRY[item.component.type].ports if p.direction=='out']
            if not ports: return
            port,ok=QInputDialog.getItem(self,'Connection','Output port',[p.name for p in ports],0,False)
            if not ok: return
            kind=next(p.signal_type for p in ports if p.name==port)
            targets=[(c,p) for c in self.project.graph.components for p in REGISTRY[c.type].ports if p.direction=='in' and p.signal_type==kind]
            labels=[f'{c.label} / {p.name} ({c.id})' for c,p in targets]
            if not labels: self.error.emit('No compatible input ports'); return
            label,ok=QInputDialog.getItem(self,'Connection','Target input',labels,0,False)
            if ok:
                c,p=targets[labels.index(label)]
                try: self.project.graph.connect(Connection(source=item.component.id,source_port=port,target=c.id,target_port=p.name))
                except ValueError as exc: self.error.emit(str(exc)); return
                self.update_edges(); self.changed.emit()
