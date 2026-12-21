"""Original display-only meshes. No forces, state updates or physics dependencies.

Coordinates are render X-forward/Y-up/Z-starboard, metres. The illustrative
hull crosses mean sea level at Y=0; no correction is applied to truth heave.
"""
from pathlib import Path
import numpy as np
from marine_sat_sim.locations import resource_root

QUALITY = {'LOW': 65, 'MEDIUM': 129, 'HIGH': 193}
ACQUIRED_DERIVED = resource_root() / 'assets' / 'visual-acquired' / 'derived'
GUI_ENV = Path(__file__).resolve().parents[1] / 'gui' / 'assets' / 'environment'
GUI_COMPONENTS = Path(__file__).resolve().parents[1] / 'gui' / 'assets' / 'components'

# Original artifacts: long-crested near-field extrusion, coarse far LOD,
# coherent tiled normal waves and .08 roughness/.92 specular highlights.
# Unique projected-coordinate caching is lossless and is not an artifact cause.
OCEAN_REPETITION_CAUSE = (
    'long-crested near-field extrusion + coarse far LOD + coherent normal-map '
    'sines and nonperiodic seams + low roughness / excessive specular response'
)
VISUAL_WAKE_CLASSIFICATION = 'VISUAL_ONLY_ENGINEERING_WAKE'
VISUAL_SEA_DETAIL_SEED = 17
# Recorded-sea share of the VISUAL sea: RECORDED_SHARE near the vessel (the seeded detail supplies
# the rest, ~0.98 Hs in quadrature) rising to 1.0 where that detail has faded, over a smoothstep in
# [LIFT_START, LIFT_END] x the longest detail reach. Keeps the far-field visual Hs ~ Hs. Visual only.
RECORDED_SHARE = .35
LIFT_START, LIFT_END = .15, .70
# Displayed Research Vessel II hull extents (Qt x, metres): file z -17.6399..13.391799 centred on
# research_vessel_mesh.LENGTH_CENTER_Z -> +-15.516. The legacy 17 m loft spans -8.0..+9.0.
RV2_TRANSOM_X_M = -15.52
RV2_STEM_X_M = 15.52
LEGACY_TRANSOM_X_M = -8.15
LEGACY_STEM_X_M = 8.6


def recorded_lift(r, reach_long):
    """Recorded share at radius r and its radial derivative (mirrors the vertex shader `lift`)."""
    r = np.asarray(r, float); reach = max(float(reach_long), 1.)
    r0, r1 = LIFT_START*reach, LIFT_END*reach
    t = np.clip((r - r0)/(r1 - r0), 0., 1.)
    lift = RECORDED_SHARE + (1. - RECORDED_SHARE)*t*t*(3. - 2.*t)
    dlift = (1. - RECORDED_SHARE)*6.*t*(1. - t)/(r1 - r0)
    return lift, dlift


def water_colors(vertices,normals,components,foam=True):
    """Subtle elevation tint, horizon blend and sparse visual-only whitecaps."""
    height=vertices[:,1];weight=np.clip(.5+height*.12,0,1)[:,None]
    rgb=np.array([.012,.038,.050])+np.array([.025,.070,.080])*weight
    distance=np.hypot(vertices[:,0],vertices[:,2])
    fade=np.clip((distance-320.)/2600.,0,1)[:,None]
    rgb=rgb*(1-.45*fade)+np.array([.05,.16,.24])*fade
    near=np.clip(1.-distance/140.,0,1)[:,None]
    rgb=rgb*(1-.08*near)+np.array([.02,.06,.07])*near
    if foam:
        hs=4*np.sqrt(np.sum(np.square(components['amplitudes']))/2)
        slope=np.sqrt(normals[:,0]**2+normals[:,2]**2)/np.maximum(normals[:,1],1e-9)
        amount=np.clip((height-.42*hs)/max(.42*hs,.01),0,1)*np.clip((slope-.14)*1.8,0,.22)
        amount=amount*np.clip(1.-distance/900.,0,1)
        rgb=rgb*(1-amount[:,None])+np.array([.58,.66,.66])*amount[:,None]
    return np.c_[np.clip(rgb,0,1),np.ones(len(height))]


def visual_sea_detail(vertices,normals,time_s,seed=VISUAL_SEA_DETAIL_SEED,amount=1.,components=None):
    """Directional multiscale VISUAL SEA REPRESENTATION, never a motion driver.

    Retain 35% of the recorded surface near the vessel (100% where the seeded
    detail has faded, see recorded_lift) and add seeded directional swell and
    medium waves. Short waves fade before the coarse far mesh can alias them.
    Analytic slopes include that fade derivative; normalized normals are never
    treated as slopes. Small optical ripples live in a mipmapped normal map.
    """
    rng=np.random.default_rng(int(seed)%(2**31))
    v=np.asarray(vertices,float).copy(); n=np.asarray(normals,float)
    x,z=v[:,0],v[:,2];radius=np.hypot(x,z)
    hs,peak,heading=1.,2*np.pi/7.,0.
    if components is not None:
        a=np.asarray(components['amplitudes'],float)
        hs=float(4*np.sqrt(np.sum(a*a)/2))
        peak=float(np.asarray(components['omega'])[np.argmax(a*a)])
        heading=float(components['direction_rad'])
    # 24 incommensurate wavelengths and directional spreading replace the
    # near-field one-direction extrusion, not just its texture.
    ratios=np.geomspace(.70,4.8,24)
    omega=peak*ratios
    k=omega**2/9.80665
    direction=heading+rng.normal(0.,.46,24)
    weights=np.exp(-.5*(np.log(ratios)/.55)**2)/np.sqrt(ratios)
    amplitudes=weights*(hs/4)*np.sqrt(2/np.sum(weights**2))*.92*float(amount)
    phase=rng.uniform(0.,2*np.pi,24)
    lift,dlift=recorded_lift(radius,max(24.,2*np.pi/k[0]*7.))   # longest detail reach (first component)
    recorded=v[:,1].copy()
    rsafe=np.maximum(radius,1e-9)
    v[:,1]=recorded*lift
    dx=-n[:,0]/np.maximum(n[:,1],1e-9)*lift+recorded*dlift*x/rsafe
    dz=-n[:,2]/np.maximum(n[:,1],1e-9)*lift+recorded*dlift*z/rsafe
    for ki,w,amp,angle,ph in zip(k,omega,amplitudes,direction,phase):
        cx,cz=np.cos(angle),np.sin(angle)
        wavelength=2*np.pi/ki
        reach=max(24.,wavelength*7.)
        fade=1./(1.+(radius/reach)**4)
        derivative=-4*(radius/reach)**3/reach*fade**2
        psi=ki*(x*cx+z*cz)-w*float(time_s)+ph
        h=amp*np.sin(psi);slope=amp*ki*np.cos(psi)
        v[:,1]+=h*fade
        dx+=slope*cx*fade+h*derivative*x/np.maximum(radius,1e-9)
        dz+=slope*cz*fade+h*derivative*z/np.maximum(radius,1e-9)
    out=np.c_[-dx,np.ones(len(v)),-dz]
    out/=np.linalg.norm(out,axis=1)[:,None]
    return v,out


def visual_surface_height(x,z,components,time_s):
    """Exact linear JONSWAP height at arbitrary visual points. Does not mutate OceanSurface.sample."""
    w=np.asarray(components['omega'],float)
    a=np.asarray(components['amplitudes'],float)
    p=np.asarray(components['phases'],float)
    heading=float(components['direction_rad'])
    x=np.asarray(x,float);z=np.asarray(z,float)
    d=x*np.cos(heading)+z*np.sin(heading)
    phase=p[None,:]-d[:,None]*(w*w/9.80665)+w[None,:]*float(time_s)
    return np.sum(np.cos(phase)*a,axis=1)


def drape_visual_wake(vertices,components,time_s,clearance_m=0.055):
    """Lift a VISUAL_ONLY wake onto the illustrated sea so it is not a buried white tape.

    Heights use the same linear sample + visual_sea_detail path as the ocean mesh.
    """
    v=np.asarray(vertices,float).copy()
    if len(v)==0:
        return v
    if components is None:
        v[:,1]+=float(clearance_m)
        return v
    h=visual_surface_height(v[:,0],v[:,2],components,time_s)
    pts=np.c_[v[:,0],h,v[:,2]]
    n=np.c_[np.zeros(len(v)),np.ones(len(v)),np.zeros(len(v))]
    vis,_=visual_sea_detail(pts,n,time_s,components=components)
    v[:,1]=vis[:,1]+float(clearance_m)
    return v


def ocean_uv(vertices):
    """Warped world UVs so the water normal map does not read as a repeating tile."""
    x=vertices[:,0];z=vertices[:,2]
    u=x*0.083+0.11*np.sin(z*0.0073+0.6)+0.06*np.sin(x*0.00205+1.1)
    v=z*0.079+0.11*np.sin(x*0.0061+1.3)+0.06*np.sin(z*0.0019+0.4)
    return np.c_[u,v]


def ocean_parameter_link(hs_m,tp_s,direction_rad):
    """GUI/debug metadata only. Visual sea uses the same Hs/Tp/heading source as physics."""
    physical=dict(hs_m=float(hs_m),tp_s=float(tp_s),direction_rad=float(direction_rad),
                  implementation='JONSWAP linear components / vessel solution')
    visual=dict(hs_m=float(hs_m),tp_s=float(tp_s),direction_rad=float(direction_rad),
                implementation='illustrative mesh + foam/wake; NOT vertex-equal to hydro')
    return dict(physical_ocean=physical,visual_ocean=visual,synchronization='PARAMETER_LINKED')


def hull_station_samples(count=97):
    t=np.linspace(0.,1.,count)
    s=t-0.12*np.sin(2*np.pi*t)
    s=(s-s[0])/(s[-1]-s[0])
    stations=-8.+17.*s
    stations[0],stations[-1]=-8.,9.
    return stations


def hull_half_beam(x):
    return np.interp(x,[-8.,-6.8,-4.6,-1.8,1.4,4.0,6.2,7.5,8.35,9.],
                     [1.58,2.14,2.50,2.55,2.50,2.20,1.58,.90,.36,.026])


def hull_sheer(x):
    return 1.22+.36*np.maximum(0.,(x-2.4)/6.6)**1.55+.10*np.maximum(0.,(x-7.1)/1.9)**2


def hull_draft(beam):
    return 1.68*(.42+.58*np.minimum(1.,np.asarray(beam)/1.55))


def hull_station_width():
    stations=hull_station_samples(97)
    return stations,hull_half_beam(stations)


def hull_v2_stations(count=121):
    """Project-original 17 m research/work visual. NOT S175. Not OEM."""
    t=np.linspace(0.,1.,count)
    t=0.5*(t**0.82)+(1.-(1.-t)**0.82)*0.5
    t=(t-t[0])/(t[-1]-t[0])
    x=-8.+17.*t
    x[0],x[-1]=-8.,9.
    half=np.interp(x,[-8.,-7.4,-5.8,-3.2,-0.4,2.2,4.6,6.4,7.6,8.4,9.],
                   [2.40,2.54,2.62,2.64,2.58,2.42,2.05,1.48,0.92,0.52,0.18])
    sheer=1.18+0.42*np.maximum(0.,(x-1.8)/7.2)**1.35+0.16*np.maximum(0.,(x-7.0)/2.0)**1.8
    draft=1.55+0.28*(half/2.62)
    return x,half,sheer,draft


def hull_v3_stations(count=89):
    """Project-original 17 m workboat visual. NOT S175. Chine + full transom."""
    t=np.linspace(0.,1.,count)
    t=0.5*(t**0.88)+(1.-(1.-t)**0.88)*0.5
    t=(t-t[0])/(t[-1]-t[0])
    x=-8.+17.*t
    x[0],x[-1]=-8.,9.
    half=np.interp(x,[-8.,-7.55,-5.4,-2.2,1.0,3.8,5.8,7.1,8.05,8.65,9.],
                   [2.26,2.56,2.70,2.72,2.62,2.30,1.76,1.16,0.66,0.30,0.04])
    sheer=1.14+0.36*np.maximum(0.,(x-1.0)/8.0)**1.22+0.24*np.maximum(0.,(x-6.6)/2.4)**1.65
    chine_y=-0.06+0.16*np.maximum(0.,(x-6.2)/2.8)
    draft=1.58+0.24*(half/2.72)
    return x,half,sheer,chine_y,draft


def hull_mesh_v3():
    """GENERIC_RESEARCH_VESSEL_VISUAL_V3. Chine workboat, not a simple loft.

    Hard chine via duplicated rings. Flat transom cap. Visual identity only.
    """
    stations,width,sheer,chine_y,draft=hull_v3_stations(89)
    # Per-station rings: keel, bilge, chine_lo, chine_hi, flare, sheer, bulwark.
    # chine_lo/hi share position so averaged normals do not round the knuckle.
    n_ring=7
    vertices=[]
    for x,b,sh,cy,dr in zip(stations,width,sheer,chine_y,draft):
        bow=float(np.clip((x-6.0)/3.0,0,1))
        flare=1.+0.16*bow
        chine_b=b*(0.90+0.04*bow)
        sheer_b=b*flare
        keel_b=0.04+0.10*(1-bow)
        rows=[
            (x, -dr, 0.0 if abs(keel_b)<1e-6 else 0.0),  # keel centre filled below
            (x, -dr*0.55, keel_b*0.55+chine_b*0.20),
            (x, cy, chine_b),
            (x, cy, chine_b),
            (x, sh*0.55+cy*0.45, (chine_b+sheer_b)*0.5),
            (x, sh, sheer_b),
            (x, sh+0.28, sheer_b*0.96),
        ]
        rows[0]=(x,-dr,0.02)
        for y,z in [(r[1],r[2]) for r in rows]:
            vertices.append([x,y,-z])
        for y,z in [(r[1],r[2]) for r in rows]:
            vertices.append([x,y,z])
    # Layout: station i has 14 verts (7 port + 7 stbd)
    per=14
    idx=[]
    n_st=len(stations)
    def ring_at(st,row,side):
        return st*per + (0 if side<0 else 7) + row
    for i in range(n_st-1):
        for side in (-1,1):
            for row in range(n_ring-1):
                if row==2:
                    continue  # do not weld chine_lo to chine_hi
                a=ring_at(i,row,side);b=ring_at(i+1,row,side)
                c=ring_at(i,row+1,side);d=ring_at(i+1,row+1,side)
                if side<0:
                    idx.extend([a,c,b,b,c,d])
                else:
                    idx.extend([a,b,c,b,d,c])
    # Transom: vertical face pairing port/starboard at station 0
    for row in range(n_ring-1):
        if row==2:
            continue
        ap=ring_at(0,row,-1);as_=ring_at(0,row,1)
        cp=ring_at(0,row+1,-1);cs=ring_at(0,row+1,1)
        idx.extend([ap,as_,cs,ap,cs,cp])
    # Stem: close last station
    for row in range(n_ring-1):
        if row==2:
            continue
        ap=ring_at(n_st-1,row,-1);as_=ring_at(n_st-1,row,1)
        cp=ring_at(n_st-1,row+1,-1);cs=ring_at(n_st-1,row+1,1)
        idx.extend([ap,cp,cs,ap,cs,as_])
    deck,di=[],[]
    for x,b,sh in zip(stations,width,sheer):
        deck.extend([[x,sh,-b],[x,sh,b]])
    for i in range(len(stations)-1):
        k=2*i;di.extend([k,k+1,k+2,k+1,k+3,k+2])
    return np.array(vertices,float),np.array(idx,int),np.array(deck,float),np.array(di,int)


def split_hull_waterline(vertices,indices,waterline_y=0.):
    """Display-only face partition at the illustrated waterline. Does not move physics."""
    faces=np.asarray(indices,dtype=np.int64).reshape(-1,3)
    centroids=np.asarray(vertices,dtype=float)[faces].mean(axis=1)
    below=centroids[:,1]<waterline_y
    return faces[~below].ravel(),faces[below].ravel()


def hull_region_colors(vertices,waterline_y=0.,boot_half=0.14):
    """Per-vertex antifouling / boot / wet / topsides. Boot sits mostly ABOVE the sea so cameras can read it."""
    y=np.asarray(vertices,float)[:,1]-float(waterline_y)
    tops=np.array([.78,.74,.64,1.])
    wet=np.array([.48,.52,.50,1.])
    boot=np.array([.06,.06,.07,1.])
    under=np.array([.42,.16,.10,1.])
    rgb=np.broadcast_to(tops,(len(y),4)).copy()
    wet_w=np.clip((y-.28)/.14,0,1)*np.clip((.62-y)/.18,0,1)
    rgb=rgb*(1-wet_w[:,None])+wet[None,:]*wet_w[:,None]
    boot_lo,boot_hi=-0.06,0.58
    in_boot=np.clip(1.-np.maximum(boot_lo-y,y-boot_hi)/.08,0,1)
    rgb=rgb*(1-in_boot[:,None])+boot[None,:]*in_boot[:,None]
    deep=np.clip((-y-0.02)/.16,0,1)
    rgb=rgb*(1-deep[:,None])+under[None,:]*deep[:,None]
    rgb[:,3]=1.
    return np.clip(rgb,0,1)


def split_hull_regions(vertices,indices,waterline_y=0.,boot_half=0.10):
    """Topsides / underwater / boot-band faces. Visual materials only."""
    faces=np.asarray(indices,dtype=np.int64).reshape(-1,3)
    centroids=np.asarray(vertices,dtype=float)[faces].mean(axis=1)
    y=centroids[:,1]
    boot=(y>=waterline_y-boot_half)&(y<=waterline_y+boot_half)
    below=y<waterline_y-boot_half
    above=y>waterline_y+boot_half
    return faces[above].ravel(),faces[below].ravel(),faces[boot].ravel()


def smooth_vertex_normals(vertices,indices):
    vertices=np.asarray(vertices,dtype=float)
    faces=np.asarray(indices,dtype=np.int64).reshape(-1,3)
    normals=np.zeros_like(vertices)
    cross=np.cross(vertices[faces[:,1]]-vertices[faces[:,0]],vertices[faces[:,2]]-vertices[faces[:,0]])
    for j in range(3):
        np.add.at(normals,faces[:,j],cross)
    lengths=np.linalg.norm(normals,axis=1)
    normals/=np.maximum(lengths[:,None],1e-12)
    return normals


def _hull_belt(stations,width,y0,y1,outboard,sign):
    verts=[];idx=[]
    n=len(stations)
    for x,b in zip(stations,width):
        verts.append([x,y0,sign*b])
        verts.append([x,y1,sign*(b+outboard)])
    for i in range(n-1):
        k=2*i
        if sign<0:
            idx.extend([k,k+2,k+1,k+1,k+2,k+3])
        else:
            idx.extend([k,k+1,k+2,k+1,k+3,k+2])
    return np.asarray(verts,float),np.asarray(idx,int)


def waterline_boot_mesh(waterline_y=0.,band=0.38,visual_draft_offset=0.):
    """Painted boot-top only. Not a foam halo. VISUAL metadata; not a displacement solver."""
    stations,width,_,_,_=hull_v3_stations(97)
    y0=waterline_y+visual_draft_offset-0.10*band
    y1=waterline_y+visual_draft_offset+0.72*band
    parts=[]
    for sign in (-1.,1.):
        parts.append(_hull_belt(stations,width,y0,y1,0.055,sign))
    verts=[];idx=[];offset=0
    for v,i in parts:
        verts.append(v);idx.append(i+offset);offset+=len(v)
    return np.vstack(verts),np.concatenate(idx)


def rubbing_strake_mesh():
    """Dark rubbing strake above the boot. Visual silhouette only."""
    stations,width,_,_,_=hull_v3_stations(64)
    parts=[]
    for sign in (-1.,1.):
        parts.append(_hull_belt(stations,width,0.52,0.70,0.048,sign))
    verts=[];idx=[];offset=0
    for v,i in parts:
        verts.append(v);idx.append(i+offset);offset+=len(v)
    return np.vstack(verts),np.concatenate(idx)


def bridge_windows_mesh():
    """Proud glazing — wraparound bridge + house sides. Metres, vessel frame."""
    panes=[
        (1.84,3.32,-1.05,0.035,0.26,0.42),(1.84,3.32,-0.35,0.035,0.26,0.42),
        (1.84,3.32,0.35,0.035,0.26,0.42),(1.84,3.32,1.05,0.035,0.26,0.42),
        (0.55,3.32,-1.56,0.50,0.24,0.035),(0.55,3.32,1.56,0.50,0.24,0.035),
        (-0.55,3.32,-1.56,0.50,0.24,0.035),(-0.55,3.32,1.56,0.50,0.24,0.035),
        (-1.58,3.30,0.0,0.035,0.22,1.05),
        (1.76,2.15,-1.20,0.03,0.18,0.28),(1.76,2.15,0.0,0.03,0.18,0.28),(1.76,2.15,1.20,0.03,0.18,0.28),
        (-2.4,2.18,-1.78,0.35,0.16,0.03),(-2.4,2.18,1.78,0.35,0.16,0.03),
    ]
    v=[];idx=[];off=0
    for cx,cy,cz,lx,ly,lz in panes:
        pts=np.array([[cx+sx*lx,cy+sy*ly,cz+sz*lz] for sx in (-1,1) for sy in (-1,1) for sz in (-1,1)])
        faces=np.array([0,1,3,0,3,2,4,7,5,4,6,7,0,4,5,0,5,1,2,3,7,2,7,6,0,2,6,0,6,4,1,5,7,1,7,3])
        v.append(pts);idx.append(faces+off);off+=8
    return np.vstack(v),np.concatenate(idx)


def survey_fittings_mesh():
    """A-frame, winch and mast radar. Survey-workboat fittings, visual-only."""
    lines=np.array([
        [[-7.35,1.22,-1.15],[-6.35,3.55,0.0]],
        [[-7.35,1.22,1.15],[-6.35,3.55,0.0]],
        [[-6.45,3.48,-0.55],[-6.45,3.48,0.55]],
        [[-6.35,3.55,0.0],[-6.15,3.85,0.0]],
        [[-5.4,1.22,0.85],[-5.4,1.85,0.85]],
        [[-3.85,2.85,0.0],[-3.85,5.35,0.0]],
        [[-3.85,5.20,-0.55],[-3.85,5.20,0.55]],
    ],float)
    frame=tube_mesh(lines, radius=0.070, sides=8)
    ang=np.linspace(0,2*np.pi,16,endpoint=False)
    dv=[];di=[]
    for y in (-0.12,0.12):
        for a in ang:
            dv.append([0.16*np.cos(a),y,0.16*np.sin(a)])
    s=16
    for j in range(s):
        a=j;b=(j+1)%s;c=s+j;d=s+(j+1)%s
        di.extend([a,c,b,b,c,d])
    dv=np.asarray(dv,float)+np.array([-5.55,1.42,0.0])
    box_pts=np.array([[-5.2+sx*0.35,1.35+sy*0.18,0.0+sz*0.22] for sx in (-1,1) for sy in (-1,1) for sz in (-1,1)])
    box_f=np.array([0,1,3,0,3,2,4,7,5,4,6,7,0,4,5,0,5,1,2,3,7,2,7,6,0,2,6,0,6,4,1,5,7,1,7,3])
    v=np.vstack([frame[0],dv,box_pts])
    i=np.concatenate([frame[1],np.asarray(di)+len(frame[0]),box_f+len(frame[0])+len(dv)])
    return v,i


def contact_foam_ribbon(scale=1.,speed_m_s=0.):
    """Local hull-contact foam in the vessel frame. VISUAL_ONLY; follows the vessel."""
    return contact_system_vessel(speed_m_s,scale=scale)[:2]


def contact_system_vessel(speed_m_s=0.,scale=1.,quality='MEDIUM'):
    """Bow + forward-shoulder + stern contact foam only. VISUAL_ONLY. Not a hull-length belt."""
    stations,width,_,_,_=hull_v3_stations(49)
    speed=abs(float(speed_m_s))
    cruise=np.clip(speed/3.2,0,1)
    rng=np.random.default_rng(VISUAL_SEA_DETAIL_SEED)
    verts=[];idx=[]
    def add_patch(x,b,half,length,y):
        for sign in (-1.,1.):
            z=sign*(b+0.03)
            base=len(verts)
            verts.extend([
                [x-length,y,z-half*0.18],
                [x+length,y,z-half*0.08],
                [x+length*0.22,y+0.018,z+sign*half],
                [x-length*0.28,y+0.018,z+sign*half*0.70],
            ])
            idx.extend([base,base+1,base+2,base,base+2,base+3])
    # Stern, forward shoulders, bow. Midships stays clear. No connected bow fan.
    zones=[(0.02,0.14),(0.70,0.86),(0.86,0.995)]
    nq={'LOW':4,'MEDIUM':7,'HIGH':9}[quality]
    for lo,hi in zones:
        for i in range(nq):
            t=lo+(hi-lo)*(i+0.28)/max(nq,1)
            x=stations[0]+t*(stations[-1]-stations[0])+rng.normal(0,0.12)
            b=float(np.interp(x,stations,width))
            add_patch(x,b,0.32+0.58*cruise,0.50+0.70*cruise,0.038+0.032*cruise)
    if not verts:
        verts=[[0.,0.02,0.],[0.2,0.02,0.],[0.1,0.02,0.2]];idx=[0,1,2]
    return np.asarray(verts,float),np.asarray(idx,int),dict(
        classification='VISUAL_ONLY',follows_vessel=True,speed_m_s=speed)


def stern_source_foam(speed_m_s=0.,quality='MEDIUM',transom_x=RV2_TRANSOM_X_M):
    """Vessel-frame stern turbulent source. Attaches to the transom. VISUAL_ONLY.

    transom_x: displayed hull transom (Qt x, m); Research Vessel II by default,
    LEGACY_TRANSOM_X_M when the legacy procedural hull is shown."""
    speed=abs(float(speed_m_s))
    transom=float(transom_x)
    gate=float(np.clip((speed-0.22)/0.65,0,1))
    rng=np.random.default_rng(VISUAL_SEA_DETAIL_SEED+3)
    n={'LOW':14,'MEDIUM':26,'HIGH':42}[quality]
    verts=[];idx=[];colors=[]
    foam=np.array([.90,.95,.95,0.92])
    sea=np.array([.10,.20,.24,0.06])
    if gate<0.05:
        z=np.zeros((3,3));z[:,1]=0.03
        return z,np.array([0,1,2]),np.zeros((3,4))
    for i in range(n):
        t=i/(n-1)
        along=0.04+t*(5.2+12*gate)+rng.uniform(-0.18,0.18)
        lat=rng.uniform(-0.70,0.70)*(0.35+1.5*t)
        w=0.34+0.70*(1-t)*gate
        x=transom-along
        y=0.045+0.012*t
        fade=t**0.62
        rgb=foam*(1-fade)+sea*fade
        base=len(verts)
        verts.extend([[x,y,lat-w],[x-0.85,y,lat-w*0.65],[x-0.85,y,lat+w*0.65],[x,y,lat+w]])
        idx.extend([base,base+1,base+2,base,base+2,base+3])
        colors.extend([rgb]*4)
    return np.asarray(verts,float),np.asarray(idx,int),np.asarray(colors,float)


def _wake_heading(row,transom_x=RV2_TRANSOM_X_M,stem_x=RV2_STEM_X_M):
    """Stern / bow points (NED x,y) of the DISPLAYED hull from the presented pose.

    Defaults are the Research Vessel II extents; pass LEGACY_* for the 17 m loft."""
    from marine_sat_sim.math.rotations import euler_rotation
    pos=np.array([row['vessel_surge_m'],row['vessel_sway_m'],row['vessel_heave_m']],float)
    R=euler_rotation(row['vessel_roll_rad'],row['vessel_pitch_rad'],row['vessel_yaw_rad'])
    stern=(pos+R@np.array([float(transom_x),0.,0.]))[:2]
    back=(R@np.array([-1.,0.,0.]))[:2]
    norm=np.linalg.norm(back)
    back=np.array([-1.,0.]) if norm<1e-9 else back/norm
    side=np.array([-back[1],back[0]])
    bow=(pos+R@np.array([float(stem_x),0.,0.]))[:2]
    return stern,back,side,bow


def _wake_strip(centre_fn,half_fn,n,down_fn,alpha_fn,rgb_fn=None):
    """Wake ribbon. RGB fades toward seawater so dissipation does not rely on ignored vertex alpha."""
    foam=np.array([.78,.86,.86])
    sea=np.array([.07,.16,.19])
    vertices=[];colors=[];indices=[]
    for i in range(n):
        t=i/(n-1)
        c=centre_fn(t);h=half_fn(t);d=down_fn(t);a=float(np.clip(alpha_fn(t),0,1))
        rgb=np.asarray(rgb_fn(t) if rgb_fn is not None else foam*(1.-t**0.65)+sea*(t**0.65),float)
        rgba=np.r_[np.clip(rgb,0,1),a]
        vertices.append([c[0]+h[0],c[1]+h[1],d])
        vertices.append([c[0]-h[0],c[1]-h[1],d])
        colors.append(rgba);colors.append(rgba)
    for i in range(n-1):
        a=2*i;indices.extend([a,a+2,a+1,a+1,a+2,a+3])
    return np.asarray(vertices,float),np.asarray(indices,int),np.asarray(colors,float)


def _concat_strips(parts):
    vertices=[];indices=[];colors=[];offset=0
    for v,i,c in parts:
        vertices.append(v);colors.append(c);indices.append(i+offset);offset+=len(v)
    return np.vstack(vertices),np.concatenate(indices),np.vstack(colors)


def engineering_wake_layers_ned(row,speed_m_s,quality='MEDIUM',transom_x=RV2_TRANSOM_X_M,stem_x=RV2_STEM_X_M):
    """VISUAL_ONLY_ENGINEERING_WAKE. Patchy foam, not two opaque polygons.

    Seeded irregular quads along a Kelvin hint and a stern trail, starting at
    the transom of the DISPLAYED hull (Research Vessel II by default; pass
    LEGACY_TRANSOM_X_M / LEGACY_STEM_X_M for the legacy loft). Near-zero
    speed: almost absent. Not a CFD wake.
    """
    speed=abs(float(speed_m_s))
    gate=float(np.clip((speed-0.28)/0.70,0,1))
    n={'LOW':16,'MEDIUM':28,'HIGH':42}[quality]
    stern,back,side,_bow=_wake_heading(row,transom_x,stem_x)
    length=(14.+min(52.,16.*max(speed,0.15)))*max(gate,0.04)
    spread=np.tan(np.deg2rad(16.0))
    rng=np.random.default_rng(VISUAL_SEA_DETAIL_SEED+int(round(speed*10)))
    foam=np.array([.80,.88,.88]);sea=np.array([.07,.16,.19])

    def patches(sign,core=False):
        parts=[]
        count=n if not core else max(10,n-4)
        run=length if not core else length*0.48
        for i in range(count):
            t=i/(count-1)
            # Keep stern-near patches; skip more as the trail dissipates.
            keep=0.92 if t<0.12 else (0.55+0.38*gate)
            if rng.random()>keep:
                continue
            along=(0.02 if t<0.08 else t)*run+rng.uniform(-0.28,0.28)
            lat=(0.40+along*spread)*sign+rng.uniform(-0.22,0.22)
            if core:
                lat=rng.uniform(-0.55,0.55)*(0.4+t)
            c=stern+back*along+side*lat
            w=(0.48+1.05*(1-t)*gate)*(0.70 if core else 1.)*rng.uniform(0.55,1.25)
            d=-0.015-0.012*t
            fade=min(0.62,t**0.65)
            rgb=foam*(1.-fade)+sea*fade
            a=gate*(1.-t)**0.62*(0.88 if core else 1.0)
            h=side*w
            v=np.array([[c[0]+h[0],c[1]+h[1],d],[c[0]-h[0],c[1]-h[1],d],
                        [c[0]-h[0]+back[0]*0.55,c[1]-h[1]+back[1]*0.55,d],
                        [c[0]+h[0]+back[0]*0.55,c[1]+h[1]+back[1]*0.55,d]],float)
            col=np.broadcast_to(np.r_[np.clip(rgb,0,1),a],(4,4)).copy()
            parts.append((v,np.array([0,1,2,0,2,3]),col))
        if not parts:
            z=np.zeros((4,3));z[:,0]=stern[0];z[:,1]=stern[1]
            parts.append((z,np.array([0,1,2,0,2,3]),np.zeros((4,4))))
        return _concat_strips(parts)

    diverging=_concat_strips([patches(-1.),patches(1.)])
    core=patches(0.,core=True)
    return dict(diverging=diverging,core=core,gate=gate,speed_m_s=speed,
                classification=VISUAL_WAKE_CLASSIFICATION)


def wake_trail_ned(row,speed_m_s,quality='MEDIUM',**hull):
    """Stern wake in NED metres at mean sea. Speed only scales the ribbon."""
    layers=engineering_wake_layers_ned(row,speed_m_s,quality,**hull)
    return layers['diverging'][0],layers['diverging'][1]


def wake_layers_ned(row,speed_m_s,quality='MEDIUM',**hull):
    """VISUAL_ONLY layered wake: diverging sheet plus a brighter core. No hydro coupling.

    hull: optional transom_x / stem_x of the displayed hull (default Research Vessel II)."""
    layers=engineering_wake_layers_ned(row,speed_m_s,quality,**hull)
    return (layers['diverging'][0],layers['diverging'][1]),(layers['core'][0],layers['core'][1])


def wake_layer_colors(row,speed_m_s,quality='MEDIUM',**hull):
    layers=engineering_wake_layers_ned(row,speed_m_s,quality,**hull)
    return layers['diverging'][2],layers['core'][2]


def grid_indices(size):
    r, c = np.meshgrid(np.arange(size-1), np.arange(size-1), indexing='ij')
    a = (r*size+c).ravel()
    return np.column_stack((a, a+size, a+1, a+size, a+size+1, a+1)).reshape(-1, 3)


class OceanSurface:
    """Exact recorded linear components at mesh vertices; coarse far-field LOD.

    Collapsing repeated projected coordinates is lossless (especially useful
    for head seas). No invented ripples, phase clock or random numbers.
    """
    def __init__(self, quality='MEDIUM', dense=False):
        n = QUALITY[quality]
        if dense:
            # Geometric wave field out to +-300 m (sinh spacing: MEDIUM 0.6 m at the vessel, 7.5 m at 300 m),
            # so swell bodies of 40-160 m wavelength stay real displaced geometry to the visual horizon
            # instead of collapsing onto 16 coarse rings beyond 65 m. Same closed-form sea, more samples.
            n = 2*n-1
            outer = np.geomspace(330., 5200., 12)
            coord = np.r_[-outer[::-1], 300.*np.sinh(np.linspace(-3.2,3.2,n))/np.sinh(3.2), outer]
        else:
            outer = np.geomspace(70., 5200., 16)
            coord = np.r_[-outer[::-1], 65.*np.sinh(np.linspace(-2.1,2.1,n))/np.sinh(2.1), outer]
        x, z = np.meshgrid(coord, coord)
        self.vertices = np.c_[x.ravel(), np.zeros(x.size), z.ravel()]
        self.indices = grid_indices(len(coord))
        self.key = None

    def sample(self, components, time_s):
        w = np.asarray(components['omega'], dtype=float)
        a = np.asarray(components['amplitudes'], dtype=float)
        p = np.asarray(components['phases'], dtype=float)
        heading = float(components['direction_rad'])
        key = (w.tobytes(), a.tobytes(), p.tobytes(), heading)
        if key != self.key:
            d = self.vertices[:, 0]*np.cos(heading)+self.vertices[:, 2]*np.sin(heading)
            distance, self.inverse = np.unique(d, return_inverse=True)
            self.spatial = p[None, :]-distance[:, None]*(w*w/9.80665)
            self.key = key
        phase = self.spatial + w[None, :]*float(time_s)
        height = np.sum(np.cos(phase)*a, axis=1)
        slope = np.sum(np.sin(phase)*(a*w*w/9.80665), axis=1)
        self.vertices[:, 1] = height[self.inverse]
        normals = np.c_[-slope*np.cos(heading), np.ones(len(slope)), -slope*np.sin(heading)]
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        self.bounds=([-5200.,float(height.min()),-5200.],[5200.,float(height.max()),5200.])
        return self.vertices.copy(), normals[self.inverse]


def hull_mesh():
    """Lofted generic 17 m research hull: rounded bilge, flared bow, transom.

    These are illustration dimensions, NOT the synthetic oscillator dataset.
    Faceting is reduced by denser bow/stern stations, more girth samples,
    rounder sections, and a dedicated sheer/bulwark ring. Smooth normals are
    computed on the FULL hull in the viewport, then faces are partitioned.
    """
    stations = hull_station_samples(97)
    width = hull_half_beam(stations)
    u = np.linspace(0., 1., 49)
    u = u-0.08*np.sin(2*np.pi*u)
    u = (u-u[0])/(u[-1]-u[0])
    angles = -np.pi/2+np.pi*u
    vertices = []
    for x, b in zip(stations, width):
        sheer = hull_sheer(x)
        draft = hull_draft(b)
        for t in angles:
            edge = float(np.clip((abs(t)-0.42*np.pi)/(0.08*np.pi),0,1))
            y = sheer-(sheer+draft)*(abs(np.cos(t))**0.92)+0.30*(edge**1.35)
            z = b*np.sin(t)*(1.+0.05*edge)
            vertices.append([x, y, z])
    idx = []
    n_ang = len(angles)
    for i in range(len(stations)-1):
        for j in range(n_ang-1):
            k = i*n_ang+j
            idx.extend([k,k+n_ang,k+1,k+1,k+n_ang,k+n_ang+1])
    for offset in [0,(len(stations)-1)*n_ang]:
        for j in range(1,n_ang-1):
            idx.extend([offset,offset+j+1,offset+j] if offset else [offset,offset+j,offset+j+1])
    deck, di = [], []
    for x,b in zip(stations,width):
        y=hull_sheer(x)
        deck.extend([[x,y,-b],[x,y,b]])
    for i in range(len(stations)-1):
        k=2*i;di.extend([k,k+1,k+2,k+1,k+3,k+2])
    return np.array(vertices), np.array(idx), np.array(deck), np.array(di)


def hull_mesh_v2():
    """GENERIC_RESEARCH_VESSEL_VISUAL_V2. Project-original. NOT S175.

    Structured stations, rounded transom, flared bow, denser girth, bulwark.
    Visual identity only; physics hull is unchanged.
    """
    stations,width,sheer,draft=hull_v2_stations(121)
    u=np.linspace(0.,1.,61)
    u=u-0.10*np.sin(2*np.pi*u)
    u=(u-u[0])/(u[-1]-u[0])
    angles=-np.pi/2+np.pi*u
    vertices=[]
    for x,b,sh,dr in zip(stations,width,sheer,draft):
        bow=float(np.clip((x-5.4)/3.6,0,1))
        for t in angles:
            edge=float(np.clip((abs(t)-0.40*np.pi)/(0.10*np.pi),0,1))
            y=sh-(sh+dr)*(abs(np.cos(t))**0.88)+0.22*(edge**1.25)+0.18*bow*(edge**1.1)
            flare=1.+0.10*bow*edge
            z=b*np.sin(t)*flare
            vertices.append([x,y,z])
    idx=[]
    n_ang=len(angles)
    for i in range(len(stations)-1):
        for j in range(n_ang-1):
            k=i*n_ang+j
            idx.extend([k,k+n_ang,k+1,k+1,k+n_ang,k+n_ang+1])
    for offset in [0,(len(stations)-1)*n_ang]:
        for j in range(1,n_ang-1):
            idx.extend([offset,offset+j+1,offset+j] if offset else [offset,offset+j,offset+j+1])
    deck,di=[],[]
    for x,b,sh in zip(stations,width,sheer):
        deck.extend([[x,sh,-b],[x,sh,b]])
    for i in range(len(stations)-1):
        k=2*i;di.extend([k,k+1,k+2,k+1,k+3,k+2])
    return np.array(vertices),np.array(idx),np.array(deck),np.array(di)


def reflector_mesh(radius=.7, focal_length=.42, rings=32, segments=96):
    """Paraboloid opens along +X, matching the unchanged actual boresight."""
    vertices=[[0.,0.,0.]]; indices=[]
    for r in np.linspace(radius/rings,radius,rings):
        for a in np.linspace(0,2*np.pi,segments,endpoint=False):
            vertices.append([r*r/(4*focal_length),r*np.cos(a),r*np.sin(a)])
    for c in range(segments):indices.extend([0,1+c,1+(c+1)%segments])
    for r in range(rings-1):
        for c in range(segments):
            a=1+r*segments+c;b=1+r*segments+(c+1)%segments
            indices.extend([a,b,a+segments,b,b+segments,a+segments])
    return np.array(vertices),np.array(indices)


def rail_mesh():
    """Original deck safety rails; line geometry in metres."""
    points=[]
    xs,widths,sheer,_,_,=hull_v3_stations(40)
    for side in [-1,1]:
        bw=widths-0.07
        for level in [.45,.92]:
            row=[[x,sh+level,side*b] for x,b,sh in zip(xs,bw,sheer)]
            for a,b in zip(row,row[1:]):points.extend([a,b])
        for x,b,sh in zip(xs[::2],bw[::2],sheer[::2]):
            points.extend([[x,sh,side*b],[x,sh+.92,side*b]])
    return np.array(points)


def bevelled_box(length,height,width,bevel=.15):
    """Original chamfered deckhouse (local centre origin), not a hull mesh."""
    x,z=length/2,width/2;b=min(bevel,x/2,z/2,height/3)
    contour=[(-x+b,-z), (x-b,-z), (x,-z+b), (x,z-b), (x-b,z), (-x+b,z), (-x,z-b), (-x,-z+b)]
    vertices=[]
    for y,inset in [(-height/2,0),(height/2-b,0),(height/2,b*.6)]:
        vertices.extend([[cx-np.sign(cx)*inset,y,cz-np.sign(cz)*inset] for cx,cz in contour])
    triangles=[]
    for r in range(2):
        for c in range(8):
            a=r*8+c;d=r*8+(c+1)%8
            triangles.extend([a,a+8,d,d,a+8,d+8])
    for offset in [0,16]:
        for c in range(1,7):
            triangles.extend([offset,offset+c+1,offset+c] if offset else [offset,offset+c,offset+c+1])
    # Duplicate faces so flat walls do not inherit an averaged curved normal.
    faces=np.array(vertices)[np.array(triangles)]
    return faces,np.arange(len(faces))


def reflector_rim(radius=.7,focal_length=.42):
    vertices=[];indices=[];segments=96;tube=8
    for a in np.linspace(0,2*np.pi,segments,endpoint=False):
        for b in np.linspace(0,2*np.pi,tube,endpoint=False):
            r=radius+.014*np.cos(b)
            vertices.append([radius**2/(4*focal_length)+.014*np.sin(b),r*np.cos(a),r*np.sin(a)])
    for i in range(segments):
        for j in range(tube):
            a=i*tube+j;b=i*tube+(j+1)%tube;c=((i+1)%segments)*tube+j;d=((i+1)%segments)*tube+(j+1)%tube
            indices.extend([a,b,c,b,d,c])
    return np.array(vertices),np.array(indices)


def tube_mesh(lines,radius=.018,sides=8):
    """Display-only tubular rails/struts, replacing subpixel line primitives."""
    vertices=[];triangles=[]
    for start,end in np.asarray(lines).reshape(-1,2,3):
        direction=end-start;length=np.linalg.norm(direction)
        if length<1e-10:continue
        direction/=length;reference=np.array([0.,1.,0.])
        if abs(direction@reference)>.95:reference=np.array([1.,0.,0.])
        u=np.cross(direction,reference);u/=np.linalg.norm(u);v=np.cross(direction,u)
        base=len(vertices)
        for p in (start,end):
            vertices.extend(p+radius*(np.cos(a)*u+np.sin(a)*v) for a in np.linspace(0,2*np.pi,sides,endpoint=False))
        for n in range(sides):
            a=base+n;b=base+(n+1)%sides
            triangles.extend([a,b,a+sides,b,b+sides,a+sides])
    return np.asarray(vertices),np.asarray(triangles)


def visual_speed_xy(row):
    """Recorded FORWARD speed for wake intensity: always 0.0 (no such channel is recorded).

    A2-05: the former `row['u_m_s'] / row['v_m_s']` read was dead (rows carry
    `vessel_u_m_s` / `vessel_v_m_s`). Those ARE recorded, but they are the seakeeping
    body-velocity oscillation about a zero-speed fixture, which must NOT drive a wake
    (viewport: "seakeeping oscillation of surge/sway is NOT forward speed"). The only
    wake source is therefore the labelled illustrated speed; this stays 0.0 until a
    scenario records a true forward speed (e.g. dataset metadata vessel_speed_m_s).
    """
    return 0.


def acquired_vessel_npz():
    return ACQUIRED_DERIVED / 'sy_carola_visual.npz'


def acquired_dish_npz():
    return ACQUIRED_DERIVED / 'generic_dish_visual.npz'


def load_triangle_npz(path):
    """Load a converted display-only triangle soup. None if the file is absent."""
    path=Path(path)
    if not path.is_file():
        return None
    data=np.load(path)
    vertices=np.asarray(data['vertices'],dtype=np.float32)
    indices=np.asarray(data['indices'],dtype=np.int32).ravel()
    if len(vertices)<3 or len(indices)<3:
        return None
    return vertices,indices


def production_hull():
    """Live display hull is GENERIC_RESEARCH_VESSEL_VISUAL_V3.

    hull_mesh() remains PROCEDURAL_FALLBACK. hull_mesh_v2 remains archived.
    The CC0 SY Carola scan remains on disk but PRODUCTION_ASSET_BLOCKED.
    """
    vertices,indices,deck,deck_i=hull_mesh_v3()
    return dict(vertices=vertices,indices=indices,deck=deck,deck_indices=deck_i,acquired=False,
                archived_cc0=acquired_vessel_npz().is_file(),
                visual_id='visual.vessel.generic-research-v3',
                fallback='procedural.loft.hull_mesh')


def production_dish():
    """GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2 thick paraboloid. CC0 STL archived."""
    from marine_sat_sim.application.visual_antenna import thick_reflector_v2
    vertices,indices=thick_reflector_v2()
    return dict(vertices=vertices,indices=indices,acquired=False,
                archived_cc0=acquired_dish_npz().is_file(),
                visual_id='visual.antenna.generic-maritime-stabilized-v2')


def sky_candidates():
    return (
        GUI_ENV / 'kloofendal_43d_clear_puresky.png',
        GUI_COMPONENTS / 'marine_sky.png',
    )


def resolved_sky_path():
    for path in sky_candidates():
        if path.is_file():
            return path
    return GUI_COMPONENTS / 'marine_sky.png'
