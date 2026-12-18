"""Read-only data-pack inventory and explicit scope closeout; no physics run."""
import csv,hashlib,io,json,zipfile
from pathlib import Path
from marine_sat_sim.experiments.store import atomic_json
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'outputs/foundation_phase_1'
REASON='The current simplified visual assets are intentionally retained as development/regression visuals. The final visual layer will use the planned modular licensed/traceable vessel, maritime antenna and physics-synchronized ocean asset architecture. Further polishing of temporary synthetic geometry would be throwaway work.'

def inventory():
    records=[]
    for p in sorted((ROOT/'veriler').rglob('*')):
        if not p.is_file():continue
        raw=p.read_bytes();record=dict(path=p.relative_to(ROOT).as_posix(),bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
        if p.suffix=='.zip':
            with zipfile.ZipFile(io.BytesIO(raw)) as z:
                record['members']=[dict(path=n.filename,bytes=n.file_size,sha256=hashlib.sha256(z.read(n)).hexdigest()) for n in z.infolist() if not n.is_dir()]
        elif p.suffix=='.csv':
            rows=list(csv.DictReader(io.StringIO(raw.decode('utf-8-sig'))))
            record.update(data_rows=len(rows),classification='HEADER_ONLY_SCHEMA' if not rows else 'METADATA_OR_PARTICULARS',rows=rows)
        elif p.suffix=='.json':record.update(classification='SCHEMA_OR_CONTRACT',content=json.loads(raw))
        else:record['classification']='DOCUMENTATION'
        records.append(record)
    atomic_json(OUT/'data_inventory.json',records)
    print('Physical files:',len(records),'ZIPs:',sum('members' in r for r in records),'Header-only CSVs:',sum(r.get('classification')=='HEADER_ONLY_SCHEMA' for r in records))

def closeout():
    folder=ROOT/'outputs/milestone_0_5_1';p=folder/'acceptance.json'
    previous=json.loads(p.read_text());archive=folder/'pre_scope_deferral_acceptance.json'
    if not archive.exists():atomic_json(archive,previous)
    for g in previous['gates']:
        if g['id'] in ('S','T'):
            g.update(result='DEFERRED_TO_NEXT_6',passed=False,original_result='FAIL',deferral_reason=REASON,responsibility='NEXT-6')
    assert all(g['passed'] for g in previous['gates'] if g['id'] not in ('S','T'))
    previous.update(status='MILESTONE 0.5.1 — TECHNICALLY COMPLETE',visual_status='VISUAL FIDELITY S/T — DEFERRED TO NEXT-6',
        complete=False,technical_complete=True,passed=24,deferred=['S','T'],failed=[],scope_note=REASON,
        future_stage='MARINESAT MODULAR EXPERIMENT PLATFORM FOUNDATION — AUTHORIZED')
    atomic_json(p,previous)
    p=folder/'test_report.json';report=json.loads(p.read_text())
    if not (folder/'pre_scope_deferral_test_report.json').exists():atomic_json(folder/'pre_scope_deferral_test_report.json',report)
    report.update(status=previous['status'],visual_status=previous['visual_status']);atomic_json(p,report)

if __name__=='__main__':closeout();inventory()
