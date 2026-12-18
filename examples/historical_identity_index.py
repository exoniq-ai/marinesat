"""Historical identity index: effective identity of every stored run record, in one file OUTSIDE the sealed run folders.

Run folders are only read (seal_legacy_run hashes them); a folder the OS refuses is skipped and counted. About 30 s over outputs/.

Usage: python -X utf8 examples/historical_identity_index.py [--root outputs] [--out outputs/phase3_20261104/historical_identity_index.json]
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import uuid
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
SRC = PROJECT / 'src'
if SRC.is_dir() and str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from marine_sat_sim.advanced.run_record import METADATA_NAME, identity_index  # noqa: E402

DEFAULT_ROOT = PROJECT / 'outputs'
DEFAULT_OUT = DEFAULT_ROOT / 'phase3_20261104' / 'historical_identity_index.json'


def write_index(index, path):
    """Atomic write; a crash leaves the previous file or nothing. A path inside a run folder is refused."""
    path = Path(path).resolve()
    if any((parent / METADATA_NAME).exists() for parent in path.parents):
        raise ValueError(f'refusing to write inside a run folder: {path}')
    temporary = path.with_name(f'{path.name}.{uuid.uuid4().hex}.tmp')
    try:
        temporary.write_text(json.dumps(index, indent=1, ensure_ascii=False, allow_nan=False), encoding='utf-8')
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description='Write the historical identity index (run folders are only read).')
    parser.add_argument('--root', type=Path, default=DEFAULT_ROOT)
    parser.add_argument('--out', type=Path, default=DEFAULT_OUT)
    args = parser.parse_args(argv)
    if not args.root.is_dir():
        parser.error(f'not a folder: {args.root}')
    index = identity_index(args.root)
    print(write_index(index, args.out))
    print(json.dumps(index['counts'], indent=1, sort_keys=True))


if __name__ == '__main__':
    main()
