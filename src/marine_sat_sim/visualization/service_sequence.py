"""Representative service choreography. No contact, thread or assembly mechanics.

The coarse PHASES keep the accepted timing contract. Each phase is subdivided into
the semantic installation STEPS below; renderer, cable plugs, fasteners and the
engineering audio layer all read the same frame, so they stay synchronized.
"""
from dataclasses import dataclass
import math

from .engineering_bench import ORIGINS,extraction_axis,fastener_layout,fastener_axis
GEOMETRY = {role:(extraction_axis(role),.65 if role in ('az_motor','el_motor','gearbox') else .42) for role in ORIGINS}
PHASES=(('FOCUS',1.),('UNLOCK',2.),('REMOVE',2.),('TRANSFER',1.5),
        ('APPROACH',2.),('ALIGN',1.),('INSTALL',1.),('LOCK',2.),('COMMIT',1.5))
DURATION=sum(t for _,t in PHASES)
# (phase, start fraction, step). Steps follow the physical service order.
STEPS=(('FOCUS',0.,'CONNECTOR_UNLOCK'),('FOCUS',.45,'CONNECTOR_DISCONNECT'),
       ('UNLOCK',0.,'FASTENERS_UNLOCK'),('UNLOCK',.4,'FASTENERS_EXTRACT'),
       ('REMOVE',0.,'COMPONENT_RELEASE'),('REMOVE',.2,'OLD_COMPONENT_EXTRACT'),
       ('TRANSFER',0.,'OLD_COMPONENT_EXTRACT'),('APPROACH',0.,'NEW_COMPONENT_APPROACH'),
       ('ALIGN',0.,'SHAFT_FLANGE_ALIGNMENT'),('INSTALL',0.,'COMPONENT_SEATING'),
       ('LOCK',0.,'FASTENERS_INSERT'),('LOCK',.55,'FASTENERS_LOCK'),
       ('COMMIT',0.,'CONNECTOR_RECONNECT'),('COMMIT',.5,'CABLE_ROUTE_UPDATE'),('COMMIT',.8,'INSTALL_COMPLETE'))
STEP_ORDER=tuple(dict.fromkeys(step for _,_,step in STEPS))
SERVICE_SIDE={'az_motor':(-1.,0.,0.),'el_motor':(0.,0.,1.),'gearbox':(0.,0.,-1.),
              'encoder':(0.,0.,-1.),'imu':(1.,0.,0.),'current_sensor':(-1.,0.,0.)}
BOLT_TRAVEL=.06
BOLT_TURNS=3.
BREAKAWAY_TURNS=.25

def smooth(value):
    x=max(0.,min(1.,value));return x*x*(3-2*x)

TOOL_DUTY=.7  # driver turns for 70 % of each fastener slot, then moves to the next

def _ramp(u,index,count):
    """Sequential, non-overlapping per-fastener progress (one tool, one bolt at a time)."""
    return max(0.,min(1.,(u*count-index)/TOOL_DUTY))

def step_at(phase,u):
    name=None;start=0.;nxt=1.
    rows=[r for r in STEPS if r[0]==phase]
    for k,(p,s,step) in enumerate(rows):
        if u>=s:name=step;start=s;nxt=rows[k+1][1] if k+1<len(rows) else 1.
    return name,(u-start)/max(nxt-start,1e-9)

@dataclass
class ServiceSequence:
    role:str
    elapsed:float=0.
    paused:bool=False
    cancelled:bool=False
    def __post_init__(self):
        if self.role not in GEOMETRY:raise ValueError('No representative service path for '+self.role)
    @property
    def done(self):return self.elapsed>=DURATION and not self.cancelled
    def advance(self,dt):
        if not self.paused and not self.cancelled:self.elapsed=min(DURATION,self.elapsed+max(0.,dt))
    def frame(self):
        time=self.elapsed;phase=PHASES[-1][0];u=1.
        for name,duration in PHASES:
            if time<duration:phase=name;u=time/duration;break
            time-=duration
        step,su=step_at(phase,u)
        if self.elapsed>=DURATION:step,su='INSTALL_COMPLETE',1.
        e=smooth(u);axis,distance=GEOMETRY[self.role]
        release=.06*smooth(min(1.,u/.2))
        offset={'REMOVE':release+(1-release)*smooth(max(0.,(u-.2)/.8)),'TRANSFER':1.,'APPROACH':1.-.8*e,'ALIGN':.2,'INSTALL':.2*(1-e)}.get(phase,0.)
        incoming=phase in ('APPROACH','ALIGN','INSTALL','LOCK','COMMIT')
        opacity=1. # Hardware stays opaque; removal is spatial, never a dissolve/spawn.
        side=SERVICE_SIDE[self.role]
        lateral=1.05*e if phase=='TRANSFER' else .7*(1-e) if phase=='APPROACH' else 0.
        bolts=[]
        count=len(fastener_layout(self.role))
        for index in range(count):
            if phase=='UNLOCK':
                a=_ramp(min(1.,u/.4),index,count);b=_ramp(max(0.,(u-.4)/.6),index,count)
                turns=BREAKAWAY_TURNS*smooth(a)+(BOLT_TURNS-BREAKAWAY_TURNS)*smooth(b);travel=BOLT_TRAVEL*smooth(b)
                rotating=(0.<a<1.) or (0.<b<1.)
            elif phase=='LOCK':
                a=_ramp(min(1.,u/.55),index,count);b=_ramp(max(0.,(u-.55)/.45),index,count)
                turns=BOLT_TURNS-(BOLT_TURNS-BREAKAWAY_TURNS)*smooth(a)-BREAKAWAY_TURNS*smooth(b)
                travel=BOLT_TRAVEL*(1-smooth(a));rotating=(0.<a<1.) or (0.<b<1.)
            else:
                out=float(phase in ('REMOVE','TRANSFER','APPROACH','ALIGN','INSTALL'))
                turns=BOLT_TURNS*out;travel=BOLT_TRAVEL*out;rotating=False
            seated=phase=='LOCK' and turns<=1e-12 or phase=='COMMIT' or phase=='FOCUS'
            bolts.append(dict(travel=travel,turns=turns,rotating=rotating,seated=bool(seated)))
        if phase=='COMMIT':
            if step=='CONNECTOR_RECONNECT':connector=dict(state='RECONNECTING',u=smooth(su))
            else:connector=dict(state='CONNECTED_NEW',u=1.)
        elif phase=='FOCUS':
            connector=dict(state='UNLOCKING',u=su) if step=='CONNECTOR_UNLOCK' else dict(state='DISCONNECTING',u=su)
        else:connector=dict(state='PARKED',u=1.)
        if self.elapsed>=DURATION:connector=dict(state='CONNECTED_NEW',u=1.)
        from .attachments import ROUTES
        if self.role not in ROUTES:connector=dict(state='NONE',u=0.)  # e.g. gearbox: no electrical lead
        moving=phase in ('REMOVE','TRANSFER','APPROACH','INSTALL') and not (phase=='REMOVE' and u<.2)
        return dict(active=not self.cancelled,phase=phase,progress=self.elapsed/DURATION,step=step,step_progress=su,
            incoming=incoming,offset=[axis[j]*distance*offset+side[j]*lateral for j in range(3)],opacity=opacity,
            axis=list(axis),bolts=bolts,connector=connector,component_moving=moving,
            classification='REPRESENTATIVE INSTALLATION GEOMETRY · VISUAL ONLY')

def _rotate(position,delta,rc,rs):
    return [position[0]+rc*delta[0]-rs*delta[2],position[1]+delta[1],position[2]+rs*delta[0]+rc*delta[2]]

def offset_nodes(nodes,mode,azimuth=0.,sequence=None,candidate=None):
    """Copy presentation nodes; domain definitions and installations are never modified."""
    from .attachments import fastener_offsets,scale_of,ROTATING
    c,s=math.cos(azimuth),math.sin(azimuth);result=[];removed=None;staged=None
    for original in nodes:
        node=dict(original);role=node['kind'];delta=[0.,0.,0.]
        rc,rs=(c,s) if role in ROTATING else (1.,0.)
        node['service_origin']=list(node['position'])
        node['service_axis']=list(GEOMETRY.get(role,((0.,1.,0.),1.))[0])
        if role in GEOMETRY:
            node['fastener_offsets']=fastener_offsets(role,scale_of(node)) if 'size' in node else fastener_layout(role)
            node['fastener_axis']=list(fastener_axis(role))
        if mode=='EXPLODED' and role in GEOMETRY:
            axis,length=GEOMETRY[role];delta=[v*length for v in axis]
        if sequence and role==sequence.role:
            state=sequence.frame();delta=state['offset'];node['service']=state
            axis,length=GEOMETRY[role];side=SERVICE_SIDE[role]
            center=[axis[j]*length*.45+side[j]*.45 for j in range(3)]
            node['service_focus']=_rotate(original['position'],center,rc,rs)
            shift=[0.,0.,0.]
            if candidate and candidate.get('seat_local') is not None and original.get('seat_local') is not None:
                shift=[candidate['seat_local'][j]-original['seat_local'][j] for j in range(3)]
            if not state['incoming'] and candidate:
                parked=[axis[j]*length+side[j]*.7+shift[j] for j in range(3)]
                staged=dict(candidate,kind='candidate',meshKind=role,instanceId='',label='STAGED · '+candidate['label'],rotation=original['rotation'])
                staged['position']=_rotate(original['position'],parked,rc,rs)
            if state['incoming'] and candidate:
                parked=[axis[j]*length+side[j]*1.05 for j in range(3)]
                removed=dict(original,kind='removed',meshKind=role,instanceId='',label='REMOVED · '+original['label'])
                removed['position']=_rotate(original['position'],parked,rc,rs)
                node.update({key:candidate[key] for key in ('label','definitionId','manufacturer','model','size','color','isMotor','shape') if key in candidate})
                node['label']='CANDIDATE · '+node['label']
                node['seated_old']=dict(original)
                if candidate.get('seat_local') is not None and original.get('seat_local') is not None:
                    # Seat correction: the candidate's own MOUNT_INTERFACE solves its origin.
                    node['position']=_rotate(original['position'],shift,rc,rs)
                    node['service_origin']=list(node['position'])
                    node['seat_local']=list(candidate['seat_local'])
                if 'size' in node:node['fastener_offsets']=fastener_offsets(role,scale_of(node))
            node['opacity']=state['opacity']
        node['service_delta_local']=list(delta)
        node['position']=_rotate(node['position'],delta,rc,rs)
        node['service_mode']=mode
        result.append(node)
    if removed:result.append(removed)
    if staged:result.append(staged)
    return result

RECORDED_CRITERION='RECORDED SCENARIO CRITERION'


def tracking_readout(row,policy=None):
    """Recorded criterion only: absent tolerance/visibility means no lock claim.

    ``tolerance_source`` names where the lock criterion came from: the row's own recorded
    ``tracking_tolerance_rad`` (RECORDED SCENARIO CRITERION, always wins) or the policy's
    ``criterion_source`` (e.g. a user-defined pointing error requirement). The HUD labels the
    number with this source, never with the policy's label alone."""
    policy=policy or {};error=row.get('pointing_error_deg')
    if row.get('tracking_tolerance_rad') is not None:
        tolerance=row['tracking_tolerance_rad'];source=RECORDED_CRITERION
    else:
        tolerance=policy.get('pointing_tolerance_rad');source=str(policy.get('criterion_source') or 'RUN POLICY')
    if error is None or not math.isfinite(float(error)):
        return dict(state='NO SAMPLES',error=None,tolerance=None,locked=False,tolerance_source=None)
    if tolerance is None or not math.isfinite(float(tolerance)) or tolerance<=0:
        return dict(state='TRACKING · CRITERION NOT DEFINED',error=float(error),tolerance=None,locked=False,tolerance_source=None)
    limit=math.degrees(tolerance)
    if 'tracking_available' in row and 'visible_count' in row:
        visible=row['visible_count']>0;available=bool(row['tracking_available'])
    elif row.get('satellite_visible') is not None:          # recorded GEO visibility of the scenario row
        visible=bool(row['satellite_visible']);available=True
    else:
        return dict(state='TRACKING · VISIBILITY NOT RECORDED',error=float(error),tolerance=limit,locked=False,tolerance_source=source)
    locked=bool(visible and available and error<=limit)
    # The controller has no acquisition mode: an unlocked, visible target is simply OUT OF TOLERANCE.
    state='GEOMETRIC POINTING LOCK' if locked else 'LOST · TARGET NOT VISIBLE' if not visible else 'OUT OF TOLERANCE'
    return dict(state=state,error=float(error),tolerance=limit,locked=locked,tolerance_source=source,
                reason=tracking_reason(row) if not locked else '')


def tracking_reason(row):
    """Recorded cause of a pointing loss, from the scientific row only (never invented):
    axis travel limits, actuator saturation (current barrier / bus voltage), wind torque
    on the dish, target visibility. Empty when nothing recorded explains it."""
    parts=[]
    limits=[a.upper() for a in ('az','el') if row.get(f'{a}_limit_hit')]
    if limits:parts.append('TRAVEL LIMIT '+'/'.join(limits))
    current=[a.upper() for a in ('az','el') if row.get(f'{a}_current_limit_active')]
    voltage=[a.upper() for a in ('az','el') if row.get(f'{a}_voltage_saturated')]
    if current or voltage:
        detail=[]
        if current:detail.append('current limit '+'/'.join(current))
        if voltage:detail.append('bus voltage '+'/'.join(voltage))
        parts.append('ACTUATOR SATURATION ('+', '.join(detail)+')')
    if row.get('satellite_visible') is False:parts.append('TARGET BELOW HORIZON')
    if not parts:
        return ''                                   # no recorded hard cause: say nothing rather than guess
    torques=[(a.upper(),row.get(f'{a}_wind_torque_Nm')) for a in ('az','el') if row.get(f'{a}_wind_torque_Nm') is not None]
    if torques:
        parts.append('WIND TORQUE '+' / '.join(f'{a} {float(t):+.1f} Nm' for a,t in torques)+(f' @ {float(row["wind_speed_mps"]):.1f} m/s' if row.get('wind_speed_mps') is not None else ''))
    return ' · '.join(parts)
