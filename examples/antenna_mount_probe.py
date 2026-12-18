"""Read-only GLB triangle/deck probe in the normalized V3 adapter frame.

No hull modifications. Candidate hits are geometry evidence, not hydrostatics.
"""
import json
import struct
from pathlib import Path
import numpy as np

PATH=Path(r'D:\MarineSat_Unreal\Assets\Source\Vessels\USS_Marijem_Bet_Mixmamo\processed\USS_Marijem_Bet_baked_zup_cm.glb')
with PATH.open('rb') as stream:
    stream.read(12)
    size,kind=struct.unpack('<II',stream.read(8));doc=json.loads(stream.read(size))
    size,kind=struct.unpack('<II',stream.read(8));blob=stream.read(size)

def accessor(i):
    a=doc['accessors'][i];v=doc['bufferViews'][a['bufferView']]
    dtype={5126:'<f4',5125:'<u4',5123:'<u2'}[a['componentType']]
    width={'SCALAR':1,'VEC3':3}[a['type']]
    return np.frombuffer(blob,dtype,count=a['count']*width,offset=v.get('byteOffset',0)+a.get('byteOffset',0)).reshape(a['count'],width)

points=[(2500+x,y) for x in (-180,-77,0,77,180) for y in (-180,-77,0,77,180)]
hits={str(p):[] for p in points}
for mesh in doc['meshes']:
    for prim in mesh['primitives']:
        verts=accessor(prim['attributes']['POSITION']).astype(float)
        verts[:,0]=14145.8837890625-verts[:,0]
        verts[:,1]+=452.7981262207
        verts[:,2]-=1681.6435546875
        tris=verts[accessor(prim['indices']).reshape(-1,3)]
        e1=tris[:,1]-tris[:,0];e2=tris[:,2]-tris[:,0]
        n=np.cross(e1,e2); horizontal=np.abs(n[:,2])>np.linalg.norm(n,axis=1)*.95
        tris=tris[horizontal];e1=e1[horizontal];e2=e2[horizontal]
        den=e1[:,0]*e2[:,1]-e1[:,1]*e2[:,0]
        for x,y in points:
            p=np.array([x,y])-tris[:,0,:2]
            u=(p[:,0]*e2[:,1]-p[:,1]*e2[:,0])/den
            v=(e1[:,0]*p[:,1]-e1[:,1]*p[:,0])/den
            mask=(u>=0)&(v>=0)&(u+v<=1)
            z=tris[:,0,2]+u*e1[:,2]+v*e2[:,2]
            hits[str((x,y))].extend(round(float(h),2) for h in z[mask] if h>0)
print(json.dumps({k:sorted(set(v)) for k,v in hits.items()},indent=2))
