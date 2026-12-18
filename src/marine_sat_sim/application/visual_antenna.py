"""Project-original GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2.

Display-only. Not OEM CAD. Not AntennaDynamics. Not an RF pattern.
Quality/proportions follow user maritime VSAT photographs (NOT SeaTel/Intellian/Orbit/Cobham).
Coordinates: render X-forward Y-up Z-starboard, metres, origin at the physics mount.

Layout (compact maritime plant — quality/mechanism only, not OEM):
  circular deck → compact AZ housing → prominent horizontal-fin electronics box
  → EL gearbox at column TOP → dish FORWARD and ABOVE the pivot.
The AZ housing must never occupy the dish aperture. Vertical cooling fins on the
column are not the reference; the heat sink is a separate horizontal-fin module.
"""
from __future__ import annotations
import numpy as np
from marine_sat_sim.application.visual_geometry import tube_mesh

EL_PIVOT_Y = 0.62
DISH_OFFSET = (0.22, 0.34, 0.0)  # vertex relative to EL pivot: forward and above
DISH_RADIUS = 0.95
DISH_FOCAL = 0.52
DISH_THICK = 0.044


def _revolve(profile, segments=72):
    profile=np.asarray(profile,float)
    ang=np.linspace(0,2*np.pi,segments,endpoint=False)
    verts=[];idx=[]
    for r,y in profile:
        for a in ang:
            verts.append([r*np.cos(a),y,r*np.sin(a)])
    n=len(profile);s=segments
    for i in range(n-1):
        for j in range(s):
            a=i*s+j;b=i*s+(j+1)%s;c=a+s;d=b+s
            idx.extend([a,c,b,b,c,d])
    return np.asarray(verts,float),np.asarray(idx,int)


def _box(cx,cy,cz,lx,ly,lz):
    pts=np.array([[cx+sx*lx,cy+sy*ly,cz+sz*lz] for sx in (-1,1) for sy in (-1,1) for sz in (-1,1)])
    faces=np.array([0,1,3,0,3,2,4,7,5,4,6,7,0,4,5,0,5,1,2,3,7,2,7,6,0,2,6,0,6,4,1,5,7,1,7,3])
    return pts,faces


def _merge(parts):
    v=[];idx=[];off=0
    for pv,pi in parts:
        v.append(pv);idx.append(np.asarray(pi)+off);off+=len(pv)
    return np.vstack(v),np.concatenate(idx)


def radome_v2_mesh():
    """Opaque maritime enclosure covering the taller finned plant."""
    profile=[
        (1.18,-0.48),(1.18,-0.40),(1.10,-0.38),(1.08,-0.08),(1.08,0.28),
        (1.04,0.58),(0.96,0.88),(0.82,1.14),(0.62,1.34),(0.38,1.48),(0.16,1.56),(0.0,1.60),
    ]
    return _revolve(profile, segments=72)


def circular_deck_mesh():
    """Aluminium equipment deck: outer flange, radial spokes, hub — photograph character."""
    outer=_revolve([(1.16,-0.48),(1.16,-0.40),(1.08,-0.40),(1.08,-0.36),(0.20,-0.36),(0.20,-0.32)],56)
    hub=_revolve([(0.38,-0.32),(0.38,-0.26),(0.18,-0.26),(0.18,-0.22)],36)
    parts=[(outer[0],outer[1]),(hub[0],hub[1])]
    for k in range(8):
        a=k*np.pi/4
        c,s=np.cos(a),np.sin(a)
        t=0.035
        pts=np.array([
            [0.22*c-t*s,-0.355,0.22*s+t*c],[1.05*c-t*s,-0.355,1.05*s+t*c],
            [1.05*c-t*s,-0.325,1.05*s+t*c],[0.22*c-t*s,-0.325,0.22*s+t*c],
            [0.22*c+t*s,-0.355,0.22*s-t*c],[1.05*c+t*s,-0.355,1.05*s-t*c],
            [1.05*c+t*s,-0.325,1.05*s-t*c],[0.22*c+t*s,-0.325,0.22*s-t*c],
        ])
        faces=np.array([0,1,2,0,2,3,4,6,5,4,7,6,0,4,5,0,5,1,3,2,6,3,6,7,0,3,7,0,7,4,1,5,6,1,6,2])
        parts.append((pts,faces))
    return _merge(parts)


def az_column_mesh():
    """Compact tan AZ housing. Structural brackets only — cooling fins live on heatsink_mesh."""
    core=_revolve([
        (0.28,-0.22),(0.28,-0.14),(0.20,-0.14),(0.20,0.50),
        (0.22,0.52),(0.18,EL_PIVOT_Y-0.04),(0.15,EL_PIVOT_Y-0.02),(0.15,EL_PIVOT_Y+0.05),
    ],48)
    collar=_revolve([(0.32,-0.22),(0.32,-0.12),(0.18,-0.12),(0.18,-0.08)],36)
    cap=_revolve([(0.22,EL_PIVOT_Y-0.08),(0.22,EL_PIVOT_Y+0.02),(0.12,EL_PIVOT_Y+0.02),(0.12,EL_PIVOT_Y+0.06)],32)
    parts=[(core[0],core[1]),(collar[0],collar[1]),(cap[0],cap[1])]
    # Four shallow structural ribs, not a cooling-fin drum.
    for k in range(4):
        a=k*np.pi/2+0.35
        c,s=np.cos(a),np.sin(a)
        r0,r1=0.195,0.255
        y0,y1=-0.06,0.48
        t=0.012
        pts=np.array([
            [r0*c-t*s,y0,r0*s+t*c],[r1*c-t*s,y0,r1*s+t*c],
            [r1*c-t*s,y1,r1*s+t*c],[r0*c-t*s,y1,r0*s+t*c],
            [r0*c+t*s,y0,r0*s-t*c],[r1*c+t*s,y0,r1*s-t*c],
            [r1*c+t*s,y1,r1*s-t*c],[r0*c+t*s,y1,r0*s-t*c],
        ])
        faces=np.array([0,1,2,0,2,3,4,6,5,4,7,6,0,4,5,0,5,1,3,2,6,3,6,7])
        parts.append((pts,faces))
    return _merge(parts)


def az_drive_mesh():
    """AZ gearbox/motor at the column base."""
    return _merge([
        _box(0.0,-0.04,0.34,0.12,0.10,0.12),
        _box(0.16,-0.02,0.34,0.08,0.07,0.08),
    ])


def az_turntable_mesh():
    return _revolve([(0.42,-0.16),(0.42,-0.10),(0.18,-0.10),(0.18,-0.06)],48)


def thick_reflector_v2(radius=DISH_RADIUS, focal=DISH_FOCAL, thickness=DISH_THICK, rings=40, segments=80):
    """Parabolic dish with depth, rim and rear shell. Opens along +X (boresight)."""
    def para(r):
        return r*r/(4*focal)
    verts=[];idx=[]
    rs=np.linspace(0,radius,rings)
    ang=np.linspace(0,2*np.pi,segments,endpoint=False)
    for r in rs:
        x=para(r)
        for a in ang:
            verts.append([x,r*np.cos(a),r*np.sin(a)])
    for r in rs:
        x=para(r)-thickness
        for a in ang:
            verts.append([x,r*np.cos(a)*0.985,r*np.sin(a)*0.985])
    s=segments
    for ring in range(rings-1):
        for j in range(s):
            a=ring*s+j;b=ring*s+(j+1)%s
            idx.extend([a,a+s,b,b,a+s,b+s])
            ba=rings*s+ring*s+j;bb=rings*s+ring*s+(j+1)%s
            idx.extend([ba,bb,ba+s,bb,bb+s,ba+s])
    front_rim=(rings-1)*s
    back_rim=rings*s+(rings-1)*s
    for j in range(s):
        a=front_rim+j;b=front_rim+(j+1)%s;c=back_rim+j;d=back_rim+(j+1)%s
        idx.extend([a,c,b,b,c,d])
    return np.asarray(verts,float),np.asarray(idx,int)


def feed_assembly_v2(radius=DISH_RADIUS, focal=DISH_FOCAL):
    """Four rim struts + substantial conical horn (photograph feed character)."""
    rim_x=radius*radius/(4*focal)
    focus=np.array([focal,0.,0.])
    lines=[]
    for a in (0.18, 2.15, -2.15, np.pi):
        rim=np.array([rim_x, 0.88*radius*np.cos(a), 0.88*radius*np.sin(a)])
        mid=0.62*rim+0.38*focus
        lines.append([rim, mid])
        lines.append([mid, focus+np.array([-0.04,0,0])])
    struts=tube_mesh(np.array(lines), radius=0.013, sides=8)
    horn=_revolve([(0.020,0.0),(0.028,0.06),(0.062,0.14),(0.095,0.22),(0.028,0.24)],24)
    hy,hi=horn
    rot=np.array([[0,1,0],[-1,0,0],[0,0,1]],float)
    hy=(rot@hy.T).T+focus+np.array([-0.03,0,0])
    return _merge([(struts[0],struts[1]),(hy,hi)])


def reflector_rear_mesh(radius=DISH_RADIUS, focal=DISH_FOCAL, thickness=DISH_THICK):
    """Rear hub + four ribs on the backshell only."""
    hub=_revolve([(0.11,-0.07),(0.11,0.07)],18)
    hv,hi=hub
    rot=np.array([[0,1,0],[-1,0,0],[0,0,1]],float)
    hv=(rot@hv.T).T+np.array([-thickness-0.02,0,0])
    parts=[(hv,hi)]
    for a in (0.0, np.pi/2, np.pi, 3*np.pi/2):
        c,s=np.cos(a),np.sin(a)
        inner=np.array([-thickness,0.08*c,0.08*s])
        outer=np.array([radius*radius/(4*focal)-thickness,0.72*radius*c,0.72*radius*s])
        pts=np.array([
            inner+np.array([0,-0.012*s,0.012*c]),inner+np.array([0,0.012*s,-0.012*c]),
            outer+np.array([0,0.012*s,-0.012*c]),outer+np.array([0,-0.012*s,0.012*c]),
            inner+np.array([-0.016,-0.012*s,0.012*c]),inner+np.array([-0.016,0.012*s,-0.012*c]),
            outer+np.array([-0.016,0.012*s,-0.012*c]),outer+np.array([-0.016,-0.012*s,0.012*c]),
        ])
        faces=np.array([0,1,2,0,2,3,4,6,5,4,7,6,0,4,5,0,5,1,3,2,6,3,6,7])
        parts.append((pts,faces))
    return _merge(parts)


def el_yoke_mesh():
    """EL rotary at the TOP of the AZ column: bearing drums + visible gearbox/actuator."""
    R=np.array([[1,0,0],[0,0,-1],[0,1,0]])
    parts=[]
    for sign in (-1.,1.):
        drum=_revolve([(0.10,-0.09),(0.10,0.09)],28)
        dv,di=drum
        dv=(R@dv.T).T+np.array([0.0,EL_PIVOT_Y,sign*0.20])
        parts.append((dv,di))
    parts.append(_box(0.0,EL_PIVOT_Y,0.0,0.08,0.08,0.16))
    parts.append(_box(-0.18,EL_PIVOT_Y,0.24,0.16,0.11,0.11))
    parts.append(_box(-0.30,EL_PIVOT_Y,0.24,0.08,0.08,0.08))
    parts.append(_box(-0.16,EL_PIVOT_Y,-0.22,0.09,0.07,0.07))
    return _merge(parts)


def dish_support_arm():
    """Connects EL pivot to the dish vertex (forward and above). Lives in the EL node."""
    ox,oy,oz=DISH_OFFSET
    end=np.array([ox,oy,oz],float)
    lines=[[np.zeros(3),end*0.55],[end*0.55,end]]
    arm=tube_mesh(np.array(lines), radius=0.038, sides=10)
    plate,_pi=_box(ox-0.03,oy,oz,0.04,0.08,0.08)
    return _merge([(arm[0],arm[1]),(plate,_pi)])


def cable_loops_mesh():
    """Dense flexible harness around AZ housing, heat sink and EL joint — photograph character."""
    lines=[]
    t=np.linspace(0,1,18)
    loops=[
        np.c_[0.36*np.cos(0.2+1.4*t), -0.12+0.72*t, 0.36*np.sin(0.2+1.4*t)+0.10*np.sin(np.pi*t)],
        np.c_[0.30*np.cos(-0.8-1.1*t)-0.02, -0.10+0.68*t, 0.30*np.sin(-0.8-1.1*t)],
        np.c_[-0.10-0.18*np.sin(np.pi*t), 0.02+0.58*t, 0.38+0.12*np.sin(2*np.pi*t)],
        np.c_[0.20+0.10*np.sin(2*np.pi*t), -0.02+0.12*np.sin(np.pi*t), 0.52-0.18*t],
        np.c_[-0.26-0.08*np.sin(np.pi*t), 0.28+0.30*t, 0.18+0.16*np.sin(np.pi*t)],
        np.c_[0.12*np.cos(1.0+1.4*t), 0.44+0.16*np.sin(np.pi*t), 0.26*np.sin(1.0+1.4*t)],
        np.c_[-0.34-0.06*np.cos(np.pi*t), -0.08+0.36*t, 0.22+0.20*t],
        np.c_[0.08+0.22*np.sin(np.pi*t), 0.06+0.48*t, -0.30-0.08*np.sin(2*np.pi*t)],
        np.c_[-0.18+0.10*np.sin(2*np.pi*t), 0.50+0.12*t, 0.28+0.06*np.cos(np.pi*t)],
    ]
    for curve in loops:
        for p,q in zip(curve[:-1],curve[1:]):
            lines.append([p,q])
    return tube_mesh(np.array(lines), radius=0.013, sides=6)


def heatsink_mesh():
    """Large horizontal-fin SSPA box — the compact-plant photograph hero. Visual-only, not OEM."""
    # Body sits on the rotating AZ stage, clear of the dish aperture.
    cx,cy,cz=-0.38,0.08,0.34
    parts=[_box(cx,cy,cz,0.14,0.12,0.18)]
    n_fin=16
    for i in range(n_fin):
        y=cy-0.11+i*0.0145
        parts.append(_box(cx-0.02,y,cz,0.17,0.0032,0.205))
    parts.append(_box(cx+0.02,cy+0.14,cz,0.10,0.04,0.12))
    parts.append(_box(cx+0.16,cy,cz,0.04,0.08,0.10))
    return _merge(parts)


def electronics_boxes_mesh():
    """Deck-fixed enclosures, photograph placement: few boxes, not clutter."""
    boxes=[
        ((0.55,-0.26,0.55),(0.22,0.08,0.12)),
        ((-0.15,-0.26,-0.72),(0.28,0.08,0.11)),
        ((-0.62,-0.26,0.20),(0.16,0.09,0.14)),
    ]
    return _merge([_box(cx,cy,cz,lx,ly,lz) for (cx,cy,cz),(lx,ly,lz) in boxes])


def bolt_ring_mesh(radius=1.10, y=-0.41, n=18, size=0.016):
    parts=[]
    for k in range(n):
        a=k*2*np.pi/n
        cx,cz=radius*np.cos(a),radius*np.sin(a)
        parts.append(_box(cx,y,cz,size,size*0.45,size))
    return _merge(parts)
