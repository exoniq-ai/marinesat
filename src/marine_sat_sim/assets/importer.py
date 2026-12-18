"""Controlled descriptor/payload import; no archives, scripts or auto-execution."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from .registry import AssetRegistry
from .models import AssetComposition, AssetDefinition


def import_asset(manifest_path, destination_root, registry, component_catalog=None):
    """Validate all bytes and dependencies before publishing a new version folder.

    Existing installed assets are never overwritten. Unknown physical models remain
    descriptor-only after import. Destination is explicitly selected by the caller.
    """
    manifest=Path(manifest_path).resolve(strict=True)
    definition=AssetDefinition.model_validate_json(manifest.read_text(encoding='utf-8'))
    if any(p.path in ('definition.asset.json','import_receipt.json') for p in definition.payloads):
        raise ValueError('Reserved imported payload filename')
    staging_registry=registry.copy()
    staging_registry.register(definition,manifest.parent)
    audit=staging_registry.validate(AssetComposition(assets={definition.kind:definition}),component_catalog)
    if not audit['valid']:raise ValueError('Asset import rejected: '+ '; '.join(audit['errors']))
    contents={p.path:staging_registry.read_payload(definition,p.path) for p in definition.payloads}
    root=Path(destination_root).resolve()
    root.mkdir(parents=True,exist_ok=True)
    target=root/(definition.asset_id+'@'+definition.version)
    if target.exists():raise ValueError('Asset version already installed; overwrite forbidden')
    with TemporaryDirectory(prefix='.asset-import-',dir=root) as temporary:
        stage=Path(temporary)/'package'
        stage.mkdir()
        for relative,data in contents.items():
            path=stage/relative;path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('xb') as output:output.write(data)
        (stage/'definition.asset.json').write_text(definition.model_dump_json(indent=2),encoding='utf-8')
        (stage/'import_receipt.json').write_text(json.dumps(dict(
            asset_id=definition.asset_id,version=definition.version,
            status='IMPORTED_DESCRIPTOR_ONLY',scientific_validation='NOT_ESTABLISHED',
            payload_sha256={p.path:p.sha256 for p in definition.payloads}),indent=2),encoding='utf-8')
        # Rename publication does not modify an existing installation on Windows.
        stage.rename(target)
    return target
