import hashlib
import pytest
from marine_sat_sim.assets.models import AssetDefinition,AssetReference,PayloadReference,DatasetProvenance
from marine_sat_sim.assets.registry import AssetRegistry
from marine_sat_sim.assets.importer import import_asset

def fixture(tmp_path):
    root=tmp_path/'source';root.mkdir()
    raw=b'Explicit user supplied reference only'
    (root/'values.txt').write_bytes(raw)
    d=AssetDefinition(asset_id='custom.fixture',version='1.0.0',kind='ValidationDataset',name='Fixture',
        provenance=DatasetProvenance(classification='USER_PROVIDED',source='Test fixture'),
        payloads=[PayloadReference(path='values.txt',sha256=hashlib.sha256(raw).hexdigest(),format='text')])
    manifest=root/'source.asset.json';manifest.write_text(d.model_dump_json(),encoding='utf-8')
    return manifest,d

def test_import_discovery_and_no_overwrite(tmp_path):
    manifest,d=fixture(tmp_path);root=tmp_path/'installed'
    target=import_asset(manifest,root,AssetRegistry())
    registry=AssetRegistry().discover(root)
    assert registry.resolve(d).asset_id==d.asset_id
    assert registry.read_payload(d,'values.txt')==b'Explicit user supplied reference only'
    with pytest.raises(ValueError,match='overwrite forbidden'):import_asset(manifest,root,AssetRegistry())
    assert (target/'definition.asset.json').is_file()

def test_corrupt_payload_no_install(tmp_path):
    manifest,d=fixture(tmp_path);(manifest.parent/'values.txt').write_bytes(b'corruption')
    with pytest.raises(ValueError,match='HASH_MISMATCH'):import_asset(manifest,tmp_path/'installed',AssetRegistry())
    assert not (tmp_path/'installed').exists()

def test_unknown_dependency_no_install(tmp_path):
    manifest,d=fixture(tmp_path)
    d.dependencies=[AssetReference(asset_id='missing.model',version='1.0.0',kind='HydrodynamicModel')]
    # Roundtrip exercises strict user manifest parsing, not trusting model objects.
    manifest.write_text(d.model_dump_json(),encoding='utf-8')
    with pytest.raises(ValueError,match='Missing asset'):import_asset(manifest,tmp_path/'installed',AssetRegistry())
