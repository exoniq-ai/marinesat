"""Offline, non-executing descriptor discovery with exact version references."""
import hashlib
from pathlib import Path
from .models import AssetDefinition,AssetComposition

class AssetRegistry:
    def __init__(self):self._records={};self._roots={}
    def copy(self):
        result=AssetRegistry()
        result._records=dict(self._records);result._roots=dict(self._roots)
        return result
    def register(self,definition,root=None):
        d=AssetDefinition.model_validate_json(definition.model_dump_json())
        encoded=d.model_dump_json()
        if d.key in self._records:
            if self._records[d.key]!=encoded:raise ValueError('Immutable asset ID/version collision')
            return
        self._records[d.key]=encoded;self._roots[d.key]=Path(root).resolve() if root is not None else None
    def resolve(self,reference):
        if reference.key not in self._records:raise ValueError('Missing asset '+str(reference.key))
        d=AssetDefinition.model_validate_json(self._records[reference.key])
        if d.kind!=reference.kind:raise ValueError('Asset kind mismatch '+str(reference.key))
        return d
    def definitions(self):return [AssetDefinition.model_validate_json(self._records[k]) for k in sorted(self._records)]
    def read_payload(self, reference, relative_path):
        """Read only a declared, contained payload and verify the returned bytes."""
        d = self.resolve(reference)
        payload = next((p for p in d.payloads if p.path == relative_path), None)
        root = self._roots[d.key]
        if payload is None or root is None:
            raise ValueError('Undeclared payload or missing asset root')
        path = (root / payload.path).resolve(strict=True)
        if not path.is_relative_to(root):
            raise ValueError('Payload escapes asset root')
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != payload.sha256:
            raise ValueError('Payload SHA-256 mismatch')
        return data
    def discover(self,root):
        root=Path(root).resolve(strict=True)
        staged=AssetRegistry();staged._records=dict(self._records);staged._roots=dict(self._roots)
        for p in sorted(root.rglob('*.asset.json')):
            if not p.resolve().is_relative_to(root):raise ValueError('Descriptor escapes discovery root')
            staged.register(AssetDefinition.model_validate_json(p.read_text(encoding='utf-8')),p.parent)
        # Missing payloads/dependencies can be audited as drafts; malformed
        # descriptors never partially replace an existing registry.
        self._records,self._roots=staged._records,staged._roots
        return self
    def payload_status(self,reference):
        d=self.resolve(reference);root=self._roots[d.key];result=[]
        for p in d.payloads:
            status='MISSING'
            if root is not None:
                path=(root/p.path).resolve()
                if not path.is_relative_to(root):status='PATH_ESCAPE'
                elif path.is_file():
                    with path.open('rb') as stream:digest=hashlib.file_digest(stream,'sha256').hexdigest()
                    status='PRESENT_HASH_VERIFIED' if digest==p.sha256 else 'HASH_MISMATCH'
            result.append(dict(path=p.path,status=status))
        return result
    def validate(self,composition,component_catalog=None,require_complete=False):
        c=AssetComposition.model_validate_json(composition.model_dump_json());errors=[];visited=set();active=set();resolved=[]
        def visit(ref):
            try:d=self.resolve(ref)
            except ValueError as e:errors.append(str(e));return
            if d.key in active:errors.append('Dependency cycle '+str(d.key));return
            if d.key in visited:return
            active.add(d.key);resolved.append(d)
            for dep in d.dependencies:visit(dep)
            for p in self.payload_status(ref):
                if p['status']!='PRESENT_HASH_VERIFIED':errors.append(f'{d.asset_id}: {p["status"]} {p["path"]}')
            if d.provenance.classification=='SOURCE_VERIFIED_PAYLOAD_MISSING':errors.append(d.asset_id+': payload explicitly missing')
            active.remove(d.key);visited.add(d.key)
        for ref in c.assets.values():visit(ref)
        for d in resolved:
            providers=[]
            for ref in d.dependencies:
                try:providers.append(self.resolve(ref))
                except ValueError:pass  # Already reported by dependency traversal.
            for key,value in d.requires.items():
                if not any(p.capabilities.get(key)==value for p in providers):errors.append(d.asset_id+': unmet capability '+key+'='+value)
            for identity in d.component_definition_ids:
                if component_catalog is None or identity not in component_catalog.definitions:errors.append('Unknown component definition '+identity)
        if require_complete:
            required={'VesselDefinition','HydrodynamicModel','OceanEnvironment','SensorPackage','AntennaDefinition','AntennaDynamics','ControllerDefinition','OrbitModel'}
            for role in sorted(required-set(c.assets)):errors.append('Missing composition role '+role)
            if not {'SatelliteDefinition','ConstellationDefinition'} & set(c.assets):errors.append('Missing tracking target')
        return dict(valid=not errors,errors=list(dict.fromkeys(errors)),execution_status='NOT_IMPLEMENTED_PHASE_1',
                    scientific_validation='NOT_ESTABLISHED',resolved=[list(d.key) for d in resolved])
