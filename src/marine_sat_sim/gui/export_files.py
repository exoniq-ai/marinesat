"""Export CSV / MAT without a half-written result. application/service.py is locked and writes results.csv before its provenance sidecar, so a failure in between would
leave two files of two runs at the target. The writer therefore works on temporary names beside the target; what it wrote is read back; only then the old files step
aside and the new ones take their names, and any failure on that way puts the old ones back. GUI layer only, no physics; nothing here runs a solver.

  place(writer, target, sidecar, rows, metadata)    raises NotPlaced: its text names the file, and the target stays as it was
  held_run(sidecar)                                 run identity of a sidecar on disk, read before anything is written, so a later lock cannot turn it into UNKNOWN

CONSTANTS: none physical. The temporary names are presentation of a transient file.
"""
from __future__ import annotations

import csv
import json
import os
import uuid
from pathlib import Path


class NotPlaced(Exception):
    """The target was not touched. file = the file that stopped it, cause = the error. written: the CSV was written and its sidecar was not (the worker's order)."""

    def __init__(self, file, cause, written=False):
        super().__init__(f'{Path(file).name}: {cause}')
        self.file = Path(file); self.cause = cause; self.written = written


def held_run(sidecar):
    """Run id (else manifest id) of a sidecar, None when it is absent or unreadable."""
    try:
        data = json.loads(Path(sidecar).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    return (data.get('run_id') or data.get('manifest_id')) if isinstance(data, dict) else None


def _verified(temporary, temporary_side, rows, metadata):
    """What was written, read back: every row in the CSV, the identity of the run in its sidecar. MAT: a file with content."""
    if temporary.stat().st_size == 0:
        raise ValueError('the file is empty')
    if temporary_side is None:
        return
    with temporary.open(newline='', encoding='utf-8') as stream:
        found = sum(1 for _ in csv.reader(stream)) - 1
    if found != len(rows):
        raise ValueError(f'{found} rows read back, {len(rows)} written')
    written = json.loads(temporary_side.read_text(encoding='utf-8'))
    if not isinstance(written, dict) or written.get('run_id') != metadata.get('run_id') or written.get('manifest_id') != metadata.get('manifest_id'):
        raise ValueError('the sidecar read back does not name this run')


def _swap(pairs):
    """pairs: (new file, target). Old targets step aside first, so a target held by another program stops the swap before anything moved. Any failure restores them."""
    tag = uuid.uuid4().hex[:8]; moved = []; placed = []
    try:
        for _, target in pairs:
            if target.exists():
                aside = target.with_name(f'{target.name}.{tag}.old')
                try:
                    os.replace(target, aside)
                except OSError as exc:
                    raise NotPlaced(target, exc) from exc
                moved.append((aside, target))
        for new, target in pairs:
            try:
                os.replace(new, target)
            except OSError as exc:
                raise NotPlaced(target, exc) from exc
            placed.append(target)
    except NotPlaced:
        for target in placed:
            target.unlink(missing_ok=True)
        for aside, target in moved:
            os.replace(aside, target)
        raise
    for aside, _ in moved:
        aside.unlink(missing_ok=True)


def place(writer, target, sidecar, rows, metadata):
    """writer(path, rows, metadata) on a temporary name, read back, then swapped in. sidecar None = one file (MAT)."""
    target = Path(target); tag = uuid.uuid4().hex[:8]
    temporary = target.with_name(f'{target.stem}.{tag}.tmp{target.suffix}')
    temporary_side = None if sidecar is None else temporary.with_suffix('.metadata.json')          # the name the locked writer gives its sidecar
    leftovers = (temporary,) if sidecar is None else (temporary, temporary_side)
    try:
        try:
            writer(str(temporary), rows, metadata)
        except Exception as exc:
            raise NotPlaced(sidecar if sidecar is not None and temporary.is_file() else target, exc, written=sidecar is not None and temporary.is_file()
                            and not temporary_side.is_file()) from exc
        try:
            _verified(temporary, temporary_side, rows, metadata)
        except (OSError, ValueError) as exc:
            raise NotPlaced(target, exc) from exc
        _swap(((temporary, target),) if sidecar is None else ((temporary_side, Path(sidecar)), (temporary, target)))
    finally:
        for file in leftovers:
            file.unlink(missing_ok=True)
