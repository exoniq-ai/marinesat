"""Acquire pinned public MSS source bytes; never overwrite an existing payload.

This is acquisition, not an assertion of hydrodynamic validation. MIT notice is
retained beside source bytes. No downloaded source is executed.
"""
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
from urllib.request import Request, urlopen

COMMIT = '98970f71a21cfe81e7e29abdcc1bb6741789cddc'
ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / 'veriler' / 'acquired' / 'mss' / COMMIT
PATHS = ['LICENSE', 'README.md',
    # s175.mat, s175ABC.mat and input.hyd (ShipX/VERES data) are deliberately not acquired or distributed:
    # the right to redistribute them is unverified. See THIRD_PARTY_NOTICES.md.
    'HYDRO/utils/readdata/read_veres_ABC.m',
    'HYDRO/utils/readdata/read_veres_TF.m']

def run():
    records = []
    for source_path in PATHS:
        url = f'https://raw.githubusercontent.com/cybergalactic/MSS/{COMMIT}/{source_path}'
        destination = DEST / source_path
        receipt = destination.with_name(destination.name + '.receipt.json')
        if destination.exists():
            record = json.loads(receipt.read_text(encoding='utf-8'))
            if sha256(destination.read_bytes()).hexdigest() != record['sha256']:
                raise ValueError(f'Existing immutable payload differs: {destination}')
        else:
            with urlopen(Request(url, headers={'User-Agent': 'MarineSat-source-audit'}), timeout=60) as response:
                data = response.read(20_000_001)
            if len(data) > 20_000_000:
                raise ValueError('Payload exceeds acquisition size limit')
            record = dict(asset_id='mss.' + Path(source_path).stem.lower().replace('_', '-'),
                source_url=url, source_revision=COMMIT,
                retrieved_utc=datetime.now(timezone.utc).isoformat(),
                license='MIT (repository LICENSE retained)', original_filename=Path(source_path).name,
                path=source_path, byte_size=len(data), sha256=sha256(data).hexdigest(),
                format=Path(source_path).suffix.lstrip('.') or 'text',
                units='SOURCE_CONVENTION_REVIEW_PENDING',
                coordinate_convention='SOURCE_CONVENTION_REVIEW_PENDING',
                scale='SOURCE_CONVENTION_REVIEW_PENDING',
                processing_history=['Downloaded source bytes without conversion'],
                validation_status='ACQUIRED_NOT_NUMERICALLY_VALIDATED')
            destination.parent.mkdir(parents=True, exist_ok=True)
            with destination.open('xb') as output:
                output.write(data)
            with receipt.open('x', encoding='utf-8') as output:
                json.dump(record, output, indent=2)
        records.append(record)
        print(source_path, record['byte_size'], record['sha256'])
    manifest = DEST / 'acquisition_manifest.json'
    if not manifest.exists():
        with manifest.open('x', encoding='utf-8') as output:
            json.dump(dict(source='MSS', revision=COMMIT, payloads=records), output, indent=2)

if __name__ == '__main__':
    run()
