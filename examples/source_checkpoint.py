"""Record source-reader evidence and a recoverable code checkpoint, not physics validation."""
import hashlib
import json
from pathlib import Path
from datetime import datetime, timezone
from zipfile import ZipFile, ZIP_DEFLATED
from marine_sat_sim.assets.mss import read_mss_vessel

ROOT = Path(__file__).resolve().parents[1]

def run():
    out = ROOT / 'outputs/source_acquisition'
    out.mkdir(parents=True, exist_ok=True)
    source = ROOT / 'veriler/acquired/mss/98970f71a21cfe81e7e29abdcc1bb6741789cddc/HYDRO/vessels_shipx/s175/s175.mat'
    if not source.is_file():
        raise SystemExit('MSS s175 ShipX data not distributed (redistribution right unverified); this script needs the file.')
    report = read_mss_vessel(source, '34acf3ee403bb4c56fd2b7c78b41462d7e151239edef575b16729083d37bbe6d').summary()
    (out/'mss_source_review.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    hashes = {}
    with ZipFile(out/f'code_checkpoint_{stamp}.zip', 'x', ZIP_DEFLATED) as archive:
        paths = [p for directory in ('src','tests','examples','docs') for p in (ROOT/directory).rglob('*')
                 if p.is_file() and '__pycache__' not in p.parts and p.suffix in ('.py','.md','.qml','.json','.toml')]
        paths += [ROOT/p for p in ('README.md','PROJECT_STATUS.md','pyproject.toml')]
        for path in sorted(paths):
            name = path.relative_to(ROOT).as_posix()
            data = path.read_bytes()
            archive.writestr(name, data)
            hashes[name] = hashlib.sha256(data).hexdigest()
        archive.writestr('CHECKPOINT_SHA256.json', json.dumps(hashes, indent=2))
    print(json.dumps(report, indent=2))

if __name__ == '__main__':
    run()
