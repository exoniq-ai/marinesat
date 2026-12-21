"""Transcribe a small factual Ku variant subset; no photos or dynamics invented."""
import hashlib
from pathlib import Path
from marine_sat_sim.antenna.definition import AntennaReference, FrequencyRange
from marine_sat_sim.assets.models import AssetDefinition, AssetReference, DatasetProvenance, PayloadReference
from build_geo_reference_assets import save_immutable

def run():
    root=Path(__file__).resolve().parents[1]/'src/marine_sat_sim/resources/assets/antenna-reference'
    root.mkdir(parents=True,exist_ok=True)
    identity=AssetReference(asset_id='antenna.intellian-v100nx-ku',version='1.0.0',kind='AntennaDefinition')
    provenance=DatasetProvenance(classification='MANUFACTURER_DATA',source='Intellian v100NX Ku variant public specifications',
        source_url_or_doi='https://intelliantech.com/en/products/nx-maritime-vsat/v100nx',
        license='Factual specification transcription only; no source media redistribution',
        units='SI: m and Hz',processing_history=['Retrieved 2026-09-14; exact time not recorded',
        'Ku column only: reflector cm to m; TX/RX GHz to Hz; no Ka variant mixing',
        'Unpublished drive, inertia, pointing accuracy, polarization and axis limits remain null'])
    model=AntennaReference(identity=identity,provenance=provenance,reflector_diameter_m=1.05,
        tx=FrequencyRange(minimum_hz=13.75e9,maximum_hz=14.5e9),
        rx=FrequencyRange(minimum_hz=10.7e9,maximum_hz=12.75e9))
    filename='intellian-v100nx-ku.json'
    data=save_immutable(root/filename,model.model_dump_json(indent=2).encode())
    descriptor=AssetDefinition(**identity.model_dump(),name='Intellian v100NX Ku factual reference (not dynamic model)',
        provenance=provenance,payloads=[PayloadReference(path=filename,sha256=hashlib.sha256(data).hexdigest(),
            format='marinesat.antenna-reference.v1')])
    save_immutable(root/'intellian-v100nx-ku.asset.json',descriptor.model_dump_json(indent=2).encode())

if __name__=='__main__':run()
