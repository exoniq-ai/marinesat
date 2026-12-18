"""Guard the real Python/QML boundary against NumPy scalar coercion."""
from pathlib import Path
import pytest
from PySide6.QtCore import QUrl
from PySide6.QtQml import QQmlEngine, QQmlComponent
from PySide6.QtWidgets import QApplication
from marine_sat_sim.application.project import new_project
from marine_sat_sim.visualization.bench_components import component_nodes
from marine_sat_sim.visualization.service_sequence import ServiceSequence, offset_nodes


@pytest.mark.parametrize('role', ['az_motor','el_motor','gearbox','encoder','imu','current_sensor'])
def test_service_positions_survive_qml_boundary(role):
    app=QApplication.instance() or QApplication([])
    engine=QQmlEngine()
    path=Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/BenchComponent.qml'
    component=QQmlComponent(engine,QUrl.fromLocalFile(str(path)))
    nodes=component_nodes(new_project(),[2.,8.55,3.],.4,0)
    candidate=next(n for n in nodes if n['kind']==role)
    for elapsed in (0.,4.,6.,7.5,10.,12.):
        transformed=offset_nodes(nodes,'SERVICE',.4,ServiceSequence(role,elapsed),candidate)
        for node in transformed:
            if node['kind'] not in (role,'removed','candidate'):continue
            entity=component.createWithInitialProperties({'componentData':node})
            assert entity is not None,[e.toString() for e in component.errors()]
            position=entity.property('position')
            assert [position.x(),position.y(),position.z()]==pytest.approx(node['position'])
            entity.deleteLater()


def test_candidate_is_staged_before_transfer_without_a_position_jump():
    nodes=component_nodes(new_project(),[2.,8.55,3.],.4,0)
    for role in ('az_motor','el_motor','gearbox','encoder','imu'):
        candidate=next(n for n in nodes if n['kind']==role)
        before=offset_nodes(nodes,'SERVICE',.4,ServiceSequence(role,6.499999),candidate)
        after=offset_nodes(nodes,'SERVICE',.4,ServiceSequence(role,6.5),candidate)
        staged=next(n for n in before if n['kind']=='candidate')
        incoming=next(n for n in after if n['kind']==role)
        assert staged['position']==pytest.approx(incoming['position'])
        assert any(n['kind']=='removed' for n in after)
