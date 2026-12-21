"""Register the Iridium NEXT element sets retrieved from Space-Track.org. Does not fabricate elements."""
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
from marine_sat_sim.assets.models import AssetDefinition, AssetReference, DatasetProvenance, PayloadReference
from marine_sat_sim.satellite.sgp4_provider import TLESatellitePayload, parse_tle_catalog
from marine_sat_sim.satellite.constellation import ConstellationPayload, ConstellationMember

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT / 'src/marine_sat_sim/resources/assets/orbit-sgp4'
CATALOG = FOLDER / 'iridium-next.tle.txt'
RETRIEVED = '2026-12-20T10:20:09+00:00'
URL = ('https://www.space-track.org/basicspacedata/query/class/gp_history/NORAD_CAT_ID/'
       '41917--41926,42803--42812,42955--42964,43070--43079,43249--43258,43478--43482,'
       '43569--43578,43922--43931,56726--56730/EPOCH/2026-09-13--2026-09-16/orderby/NORAD_CAT_ID,EPOCH/format/tle')
ORBIT = AssetReference(asset_id='orbit.sgp4-teme', version='1.0.0', kind='OrbitModel')
SELECTED = {
    'IRIDIUM 105': dict(asset_id='satellite.iridium-105', start='2026-09-14T11:41:25+00:00',
                        note='LEO engineering pass near maximum elevation from 36N 30E'),
    'IRIDIUM 165': dict(asset_id='satellite.iridium-165', start='2026-09-14T11:32:15+00:00',
                        note='Highest-elevation Iridium NEXT candidate in the same local window'),
    'IRIDIUM 118': dict(asset_id='satellite.iridium-118', start='2026-09-14T08:42:15+00:00',
                        note='Handover fixture member B'),
    'IRIDIUM 121': dict(asset_id='satellite.iridium-121', start='2026-09-14T08:42:15+00:00',
                        note='Handover fixture member A'),
}


def dump(path, model):
    path.write_text(model.model_dump_json(indent=2)+'\n', encoding='utf-8')


def run():
    FOLDER.mkdir(parents=True, exist_ok=True)
    raw = CATALOG.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    provenance = DatasetProvenance(
        classification='PUBLISHED_MODEL',
        source='18th Space Defense Squadron (USSPACECOM) element sets of the Iridium NEXT satellites, via Space-Track.org',
        source_url_or_doi=URL,
        retrieved_utc=RETRIEVED,
        license=('Basic SSA data redistributed under the USSPACECOM blanket approval for data accessed via '
                 'Space-Track.org, with citation; not under the GPL; not a MarineSat-authored ephemeris; '
                 'not timeless truth'),
        units='SGP4 TLE: km internally in sgp4, converted to metres; angles degrees in TLE',
        coordinate_convention='SGP4 TEME of date; see docs/ORBIT_FRAME_CONVENTIONS.md',
        processing_history=[
            'Element sets first obtained from CelesTrak (GROUP=iridium-NEXT) on 2026-09-15; replaced on '
            '2026-12-20 by the Space-Track gp_history records with the same NORAD numbers and the same epochs',
            'The query returns every record in the epoch range; for each NORAD number the record with the epoch of '
            'the earlier CelesTrak copy was kept (80 records)',
            'Lines 1 and 2 copied unchanged from Space-Track; name lines are the Space-Track object names '
            '(same query with format/3le, without the leading "0 ", padded to 24 characters)',
            'Largest SGP4 position difference between the two copies over +-2 days: 1.43 m; the paper example '
            'satellite IRIDIUM 165 is numerically identical',
            'Individual satellites extracted without altering line contents',
            'Element epoch is TLE epoch, not retrieval time',
        ])
    receipt = dict(source=provenance.source, source_url_or_doi=URL, retrieved_utc=RETRIEVED,
                   sha256=digest, bytes=len(raw), format='3LE',
                   sgp4='sgp4==2.25 MIT Brandon Rhodes', polar_motion='NOT_MODELED')
    receipt_path = FOLDER / 'iridium-next.receipt.json'
    receipt_path.write_text(json.dumps(receipt, indent=2)+'\n', encoding='utf-8')
    catalog_payload = PayloadReference(path='iridium-next.tle.txt', sha256=digest, format='tle.3le')
    receipt_payload = PayloadReference(
        path='iridium-next.receipt.json',
        sha256=hashlib.sha256(receipt_path.read_bytes()).hexdigest(),
        format='marinesat.orbit-receipt.v1')
    dump(FOLDER/'orbit-sgp4-teme.asset.json', AssetDefinition(
        asset_id='orbit.sgp4-teme', version='1.0.0', kind='OrbitModel',
        name='SGP4 TEME provider (sgp4==2.25)', provenance=provenance,
        payloads=[catalog_payload, receipt_payload],
        capabilities={'orbit_model': 'sgp4_teme', 'fidelity': 'SGP4_TEME_NOT_GCRF',
                      'earth_fixed': 'ECEF_PEF_NO_POLAR_MOTION'}))
    elements = {tle.name: tle for tle in parse_tle_catalog(CATALOG.read_text(encoding='ascii'), provenance)}
    missing = [name for name in SELECTED if name not in elements]
    if missing:
        raise RuntimeError('Catalog missing '+', '.join(missing))
    for name, spec in SELECTED.items():
        tle = elements[name]
        norad = int(tle.line1[2:7])
        satellite = AssetReference(asset_id=spec['asset_id'], version='1.0.0', kind='SatelliteDefinition')
        payload = TLESatellitePayload(
            satellite=satellite, orbit=ORBIT, name=name, norad_cat_id=norad,
            line1=tle.line1, line2=tle.line2, provenance=provenance,
            default_simulation_start_utc=datetime.fromisoformat(spec['start']),
            catalog_sha256=digest)
        payload_name = spec['asset_id'].split('.', 1)[1]+'.json'
        payload_path = FOLDER / payload_name
        dump(payload_path, payload)
        dump(FOLDER/(spec['asset_id'].split('.', 1)[1]+'.asset.json'), AssetDefinition(
            asset_id=spec['asset_id'], version='1.0.0', kind='SatelliteDefinition',
            name=name+' public TLE', provenance=provenance,
            dependencies=[ORBIT],
            payloads=[PayloadReference(path=payload_name,
                                       sha256=hashlib.sha256(payload_path.read_bytes()).hexdigest(),
                                       format='marinesat.tle.v1')],
            capabilities={'norad_cat_id': str(norad), 'element_type': 'TLE',
                          'default_simulation_start_utc': spec['start']}))
    members = [
        ConstellationMember(satellite=AssetReference(asset_id='satellite.iridium-121', version='1.0.0',
                                                     kind='SatelliteDefinition'), rank_priority=0),
        ConstellationMember(satellite=AssetReference(asset_id='satellite.iridium-118', version='1.0.0',
                                                     kind='SatelliteDefinition'), rank_priority=1)]
    constellation_ref = AssetReference(asset_id='constellation.iridium-next-handover-fixture',
                                       version='1.0.0', kind='ConstellationDefinition')
    constellation = ConstellationPayload(
        constellation=constellation_ref, members=members, elevation_mask_rad=0.,
        provenance=DatasetProvenance(
            classification='PUBLISHED_MODEL',
            source='Two-member Iridium NEXT engineering subset from the same Space-Track element sets',
            source_url_or_doi=URL, retrieved_utc=RETRIEVED,
            license=provenance.license, coordinate_convention=provenance.coordinate_convention,
            processing_history=['Selected IRIDIUM 121 then IRIDIUM 118 because a natural KEEP_WHILE_VISIBLE handover occurs at 2026-09-14T08:43:55Z from 36N 30E when simulation starts 2026-09-14T08:42:15Z',
                                'Not the full Iridium constellation and not a service-availability claim']),
        default_simulation_start_utc=datetime.fromisoformat('2026-09-14T08:42:15+00:00'))
    const_path = FOLDER / 'iridium-next-handover.json'
    dump(const_path, constellation)
    dump(FOLDER/'iridium-next-handover.asset.json', AssetDefinition(
        asset_id='constellation.iridium-next-handover-fixture', version='1.0.0',
        kind='ConstellationDefinition', name='Iridium NEXT two-member handover fixture',
        provenance=constellation.provenance,
        dependencies=[m.satellite for m in members]+[ORBIT],
        payloads=[PayloadReference(path='iridium-next-handover.json',
                                   sha256=hashlib.sha256(const_path.read_bytes()).hexdigest(),
                                   format='marinesat.constellation.v1')],
        capabilities={'policy': 'KEEP_WHILE_VISIBLE_ELSE_HIGHEST',
                      'classification': 'ENGINEERING_SIMULATION_NOT_SERVICE_AVAILABILITY'}))
    print(json.dumps(dict(catalog_sha256=digest, satellites=list(SELECTED), receipt=RETRIEVED), indent=2))


if __name__ == '__main__':
    run()
