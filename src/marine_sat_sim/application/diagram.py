"""Display-only model layout and obstacle-avoiding orthogonal routing."""
import heapq
import math

LAYOUT = {
    'ocean':(0,0),'hydro':(0,1),'seakeeping':(1,0),'vessel':(2,0),'mount':(2,1),
    'wind':(3,0),'antenna':(3,1),'az_motor':(2,2),'el_motor':(2,3),
    'satellite':(0,3),'pid':(1,3),'drive':(1,4),
    'az_axis':(4,0),'el_axis':(4,1),'dish':(4,2),'gearbox':(4,3),
    'imu':(0,5),'encoder':(1,5),'current_sensor':(2,5),
    'logger':(3,4),'scope':(4,4),
}


def layout_positions(components):
    return {c.id:tuple(v*s for v,s in zip(LAYOUT.get(c.id,(i%6,6+i//6)),(352,208))) for i,c in enumerate(components)}


def orthogonal_route(start, end, rectangles, step=16):
    """A* on a Manhattan lattice with expanded node obstacles and bend cost.

    Endpoint leads are outside their own node. Routes never cross label boxes;
    edge-edge crossings remain possible and are not electrical junctions.
    """
    a=(start[0]+32,start[1]);b=(end[0]-32,end[1])
    first=(round(a[0]/step),round(a[1]/step));last=(round(b[0]/step),round(b[1]/step))
    blocked=set()
    for x,y,w,h in rectangles:
        for gx in range(math.ceil((x-8)/step),math.floor((x+w+8)/step)+1):
            for gy in range(math.ceil((y-8)/step),math.floor((y+h+8)/step)+1):blocked.add((gx,gy))
    blocked.discard(first);blocked.discard(last)
    allx=[p[0] for p in blocked]+[first[0],last[0]];ally=[p[1] for p in blocked]+[first[1],last[1]]
    bounds=(min(allx)-5,max(allx)+5,min(ally)-5,max(ally)+5)
    origin=(*first,-1);cost={origin:0};previous={};queue=[(0,0,origin)];finish=None
    while queue:
        _,g,state=heapq.heappop(queue)
        if cost.get(state)!=g:continue
        x,y,d=state
        if (x,y)==last:finish=state;break
        for direction,(dx,dy) in enumerate(((1,0),(0,1),(-1,0),(0,-1))):
            nx,ny=x+dx,y+dy
            if (nx,ny) in blocked or not(bounds[0]<=nx<=bounds[1] and bounds[2]<=ny<=bounds[3]):continue
            candidate=g+1+(0 if d in (-1,direction) else .4);ns=(nx,ny,direction)
            if candidate<cost.get(ns,float('inf')):
                cost[ns]=candidate;previous[ns]=state
                heapq.heappush(queue,(candidate+abs(nx-last[0])+abs(ny-last[1]),candidate,ns))
    if finish is None:return []  # no deceptive straight line through a component
    points=[]
    while finish!=origin:
        points.append((finish[0]*step,finish[1]*step));finish=previous[finish]
    points.append((first[0]*step,first[1]*step));points.reverse()
    path=[start,a,(points[0][0],a[1]),*points,(points[-1][0],b[1]),b,end]
    clean=[]
    for point in path:
        if clean and point==clean[-1]:continue
        while len(clean)>1 and ((clean[-2][0]==clean[-1][0]==point[0]) or (clean[-2][1]==clean[-1][1]==point[1])):clean.pop()
        clean.append(point)
    return clean
