"""Offline asset and pure visual geometry contracts; no physics modifications."""
import hashlib
import numpy as np
import pytest
from PySide6.QtGui import QImage
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.visual_geometry import tube_mesh,rail_mesh
from marine_sat_sim.application.visual_geometry import hull_mesh,bevelled_box
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.components.binding import validate_definition
from marine_sat_sim.gui.product_assets import catalog_with_visual_candidates,image_path,key_values


def test_visual_catalog_does_not_modify_installed_definitions():
    a=assembly_for(new_project());before=a.model_dump_json();catalog=catalog_with_visual_candidates(a)
    assert a.model_dump_json()==before
    assert all(catalog.definitions[key]==d for key,d in a.definitions.items())
    motors=[d for d in catalog.definitions.values() if d.category=='MOTOR']
    assert len(motors)==6
    for d in motors:validate_definition(d)


@pytest.mark.parametrize('category',['MOTOR','GEARBOX','ENCODER','IMU','CURRENT SENSOR','MOUNT','ANTENNA','CONTROLLER','DATA LOGGER','VESSEL'])
def test_offline_preview_is_decodable(category):
    catalog=catalog_with_visual_candidates(assembly_for(new_project()))
    definitions=[d for d in catalog.definitions.values() if d.category==category]
    assert definitions
    for d in definitions:
        image=QImage(str(image_path(d)))
        assert not image.isNull() and image.width()>=1024 and image.height()>=768


def test_motor_variants_have_distinct_offline_art():
    catalog=catalog_with_visual_candidates(assembly_for(new_project()))
    hashes={hashlib.sha256(image_path(d).read_bytes()).hexdigest() for d in catalog.definitions.values() if d.category=='MOTOR'}
    assert len(hashes)==6


def test_card_values_are_installed_parameter_values():
    a=assembly_for(new_project());d=a.definitions['generic.motor.baseline']
    assert key_values(d)=='24 V · 0.2 N m/A · 2 ohm'


def test_tubular_rail_mesh_finite_connected_and_original_extent():
    lines=rail_mesh();vertices,triangles=tube_mesh(lines)
    assert vertices.shape[1]==3 and np.isfinite(vertices).all()
    assert triangles.min()==0 and triangles.max()<len(vertices)
    assert np.all(vertices.min(axis=0)>=lines.min(axis=0)-.019)
    assert np.all(vertices.max(axis=0)<=lines.max(axis=0)+.019)


def test_vessel_mesh_normals_face_outward_and_deck_faces_up():
    vertices,indices,deck,deck_indices=hull_mesh()
    faces=vertices[indices.reshape(-1,3)]
    normals=np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0])
    centers=faces.mean(axis=1)
    # The illustrated hull encloses the origin; inward normals darken it.
    assert np.all(np.sum(normals*centers,axis=1)>0)
    faces=deck[deck_indices.reshape(-1,3)]
    assert np.all(np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0])[:,1]>0)


def test_equipment_housing_all_faces_point_outward():
    vertices,indices=bevelled_box(4.,2.,3.)
    faces=vertices[indices.reshape(-1,3)]
    normals=np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0])
    assert np.all(np.sum(normals*faces.mean(axis=1),axis=1)>0)
