"""A* de ocho vecinos sobre mapa de ocupacion inflado por radio del robot."""
import heapq
import math

STEP=.15
LIMIT_X=4.5
LIMIT_Y=3.4
ROBOT_RADIUS=.85
ARRIVAL=1.35
OBSTACLE=(1.4,0,.50,.80)  # mapa conocido de obstaculos, no objetivos


def distance(a,b): return math.hypot(a[0]-b[0],a[1]-b[1])
def grid(p): return (round(p[0]/STEP),round(p[1]/STEP))
def world(p): return (p[0]*STEP,p[1]*STEP)
def rect_distance(p,r):
    x,y,w,h=r
    return math.hypot(max(abs(p[0]-x)-w/2,0),max(abs(p[1]-y)-h/2,0))


# Buscar una ruta libre mediante el algoritmo A*.
def plan(start,goal,objects):
    rects=[OBSTACLE]+[(x,y,.45,.45) for x,y in objects]
    def free(p):
        return abs(p[0])<=LIMIT_X-ROBOT_RADIUS and abs(p[1])<=LIMIT_Y-ROBOT_RADIUS and all(rect_distance(p,r)>=ROBOT_RADIUS for r in rects)
    def line(a,b):
        n=max(1,math.ceil(distance(a,b)/.04))
        return all(free((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)) for i in range(n+1))
    if not free(start): return []
    src=grid(start)
    if not line(start,world(src)):
        candidates=[(src[0]+i,src[1]+j) for i in (-1,0,1) for j in (-1,0,1)]
        candidates=[c for c in candidates if line(start,world(c))]
        if not candidates: return []
        src=min(candidates,key=lambda c:distance(start,world(c)))
    # Cualquier posicion segura en el anillo de llegada; no se va al centro del objeto.
    goals=set()
    for i in range(-math.ceil(LIMIT_X/STEP),math.ceil(LIMIT_X/STEP)+1):
        for j in range(-math.ceil(LIMIT_Y/STEP),math.ceil(LIMIT_Y/STEP)+1):
            p=world((i,j)); d=distance(p,goal)
            if 1.12<=d<=1.25 and free(p): goals.add((i,j))
    if not goals: return []
    def heuristic(c): return max(0,distance(world(c),goal)-1.25)
    queue=[(heuristic(src),0.,src)]; prev={src:None}; cost={src:0.}; end=None
    while queue:
        _,g,c=heapq.heappop(queue)
        if g>cost[c]+1e-9: continue
        if c in goals: end=c; break
        for i in (-1,0,1):
            for j in (-1,0,1):
                if not (i or j): continue
                nxt=(c[0]+i,c[1]+j)
                if not line(world(c),world(nxt)): continue
                ng=g+STEP*math.hypot(i,j)
                if ng<cost.get(nxt,float('inf')):
                    cost[nxt]=ng; prev[nxt]=c; heapq.heappush(queue,(ng+heuristic(nxt),ng,nxt))
    if end is None: return []
    path=[]; c=end
    while c is not None: path.append(world(c)); c=prev[c]
    path=[start]+path[::-1]
    # Atajos unicamente si todo el segmento conserva la separacion de seguridad.
    result=[start]; i=0
    while i<len(path)-1:
        j=len(path)-1
        while j>i+1 and not line(path[i],path[j]): j-=1
        result.append(path[j]); i=j
    return result
