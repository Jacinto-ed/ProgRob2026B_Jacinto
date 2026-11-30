"""A* de ocho vecinos con huella inflada, conectores exactos y suavizado seguro.
No contiene rutas ni posiciones iniciales de mercancía.
"""
import heapq
import math
from .warehouse_layout import HALF_X, HALF_Y, PALLET_SIZE, EMPTY_RADIUS, LOADED_RADIUS, DOCK_OFFSET
from .planner import distance, rect_distance
STEP=.15

def shift(p,h,d): return (p[0]+d*math.cos(h),p[1]+d*math.sin(h))

def length(path): return sum(distance(a,b) for a,b in zip(path,path[1:]))

class Grid:
    def __init__(self,rects,radius): self.rects=tuple(rects); self.radius=radius
    def free(self,p):
        r=self.radius
        return abs(p[0])<=HALF_X-r and abs(p[1])<=HALF_Y-r and all(rect_distance(p,x)>=r for x in self.rects)
    def line(self,a,b):
        n=max(1,math.ceil(distance(a,b)/.045))
        return all(self.free((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)) for i in range(n+1))
    def plan(self,start,goal):
        if not self.free(start) or not self.free(goal): return []
        if self.line(start,goal): return [start,goal]
        def world(c): return (c[0]*STEP,c[1]*STEP)
        def nearby(p):
            x,y=(round(v/STEP) for v in p)
            return [(x+i,y+j) for i in range(-2,3) for j in range(-2,3) if self.line(p,world((x+i,y+j)))]
        sources=nearby(start); targets=set(nearby(goal))
        if not sources or not targets: return []
        cost={c:distance(start,world(c)) for c in sources}; prev={c:None for c in sources}
        queue=[(g+distance(world(c),goal),g,c) for c,g in cost.items()]; heapq.heapify(queue); end=None
        while queue:
            _,g,c=heapq.heappop(queue)
            if g>cost[c]+1e-10: continue
            if c in targets: end=c; break
            for i in (-1,0,1):
                for j in (-1,0,1):
                    if not (i or j): continue
                    nxt=(c[0]+i,c[1]+j)
                    if not self.line(world(c),world(nxt)): continue
                    ng=g+STEP*math.hypot(i,j)
                    if ng+1e-10<cost.get(nxt,float('inf')):
                        cost[nxt]=ng;prev[nxt]=c;heapq.heappush(queue,(ng+distance(world(nxt),goal),ng,nxt))
        if end is None: return []
        p=[]
        while end is not None: p.append(world(end));end=prev[end]
        p=[start]+p[::-1]+[goal]; out=[start]; i=0
        while i<len(p)-1:
            j=len(p)-1
            while j>i+1 and not self.line(p[i],p[j]): j-=1
            if distance(out[-1],p[j])>1e-8: out.append(p[j])
            i=j
        return out if len(out)>1 else [start,goal]

def rectangles(obstacles,objects,exclude=None):
    return list(obstacles)+[(p[0],p[1],PALLET_SIZE,PALLET_SIZE) for c,p in objects.items() if c!=exclude]

# Seleccionar una aproximacion accesible a la tarima.
def choose_pick(start,center,rects,other_rects,headings=(0.,math.pi)):
    """A* a una pose de preaproximación; último segmento recto hasta la tarima.
    Las dos entradas longitudinales son compatibles con los túneles de la tarima.
    """
    grid=Grid(rects,EMPTY_RADIUS); dock_grid=Grid(other_rects,EMPTY_RADIUS)
    # Preserve the proven long approach when available. If camera bias or
    # geometry blocks it, search shorter staging distances, never weaken the
    # obstacle inflation. 1.30 m leaves room before the 1.12 m entry gate.
    for offset in (1.65,1.40,1.50,1.30):
        choices=[]
        for h in headings:
            stage=shift(center,h,-offset); dock=shift(center,h,-DOCK_OFFSET)
            if not dock_grid.line(stage,dock): continue
            path=grid.plan(start,stage)
            if path: choices.append((length(path),h,stage,path))
        if choices: return min(choices,key=lambda c:c[0])
    return None

# Calcular la aproximacion y retirada del deposito.
def choose_drop(start,zone,rects,offset=DOCK_OFFSET,heading_hint=0.):
    """Planifica hasta la entrada de descarga. Último tramo recto en reversa.
    Se evalúan cuatro orientaciones y se reserva espacio para retirar las horquillas.
    """
    grid=Grid(rects,LOADED_RADIUS); empty=Grid(rects,EMPTY_RADIUS); choices=[]
    for h in (0.,math.pi,math.pi/2,-math.pi/2):
        base=shift(zone,h,-offset); stage=shift(base,h,.85); retreat=shift(base,h,-.95)
        if not grid.line(stage,base) or not empty.line(base,retreat): continue
        path=grid.plan(start,stage)
        if path:
            cost=length(path)+.45*abs(math.atan2(math.sin(h-heading_hint),math.cos(h-heading_hint)))
            choices.append((cost,h,base,stage,retreat,path))
    return min(choices,key=lambda c:c[0]) if choices else None
