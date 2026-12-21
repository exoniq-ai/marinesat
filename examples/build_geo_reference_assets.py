"""Build factual nominal-slot descriptors, not redistributed operator media.

The radius is a declared approximation inherited from the existing GEO model,
NOT a manufacturer/operator measurement or orbital ephemeris.
"""
import hashlib
import json
from pathlib import Path
from marine_sat_sim.assets.models import AssetDefinition, AssetReference, DatasetProvenance, PayloadReference
from marine_sat_sim.satellite.reference import NominalGEOReference

ROOT = Path(__file__).resolve().parents[1] / 'src/marine_sat_sim/resources/assets/geo-reference'

def save_immutable(path, data):
    if path.exists():
        if json.loads(path.read_bytes()) != json.loads(data):
            raise ValueError('Existing asset version differs; create a new version')
        return path.read_bytes()
    with path.open('xb') as stream: stream.write(data)
    return data

def run():
    ROOT.mkdir(parents=True, exist_ok=True)
    orbit = AssetReference(asset_id='orbit.nominal-geo', version='1.0.0', kind='OrbitModel')
    orbit_asset = AssetDefinition(**orbit.model_dump(), name='Nominal circular equatorial GEO approximation',
        provenance=DatasetProvenance(classification='SYNTHETIC', source='Existing MarineSat GEO geometric approximation; not measured orbit'),
        capabilities={'orbit_model':'nominal_geo','fidelity':'NOT_EPHEMERIS'})
    save_immutable(ROOT/'nominal-geo.asset.json', orbit_asset.model_dump_json(indent=2).encode())
    for name, url in [('5b','https://turksat.com.tr/en/satellite-fleet/turksat-5b'),
                      ('6a','https://www.turksat.com.tr/en/satellite/satellite-fleet')]:
        satellite = AssetReference(asset_id='satellite.turksat-'+name,version='1.0.0',kind='SatelliteDefinition')
        provenance=DatasetProvenance(classification='OPERATOR_DATA',source='Türksat published nominal orbital slot only',
            source_url_or_doi=url,retrieved_utc=None,
            license='Factual slot transcription only; operator media not redistributed',
            units='longitude degrees east',coordinate_convention='ECEF equatorial nominal slot',
            processing_history=['Nominal 42 degrees East transcribed from operator page on 2026-09-14; exact retrieval time not recorded'])
        model=NominalGEOReference(satellite=satellite,orbit=orbit,provenance=provenance,
            longitude_deg=42,radius_m=42164000,
            radius_basis='MarineSat nominal GEO approximation; NOT operator-measured radius')
        data=model.model_dump_json(indent=2).encode()
        filename='turksat-'+name+'.json'
        data=save_immutable(ROOT/filename,data)
        descriptor=AssetDefinition(**satellite.model_dump(),name='Türksat '+name.upper()+' nominal slot reference',
            provenance=provenance,dependencies=[orbit],
            payloads=[PayloadReference(path=filename,sha256=hashlib.sha256(data).hexdigest(),format='marinesat.nominal-geo.v1')])
        save_immutable(ROOT/('turksat-'+name+'.asset.json'),descriptor.model_dump_json(indent=2).encode())

if __name__ == '__main__':run()
