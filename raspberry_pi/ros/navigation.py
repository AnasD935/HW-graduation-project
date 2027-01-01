"""Kinematic navigation, metres in an ENU frame. No ROS or hardware side effects."""
import heapq
import math

RADIUS=.30
GRID=.10
HOME=(0.,-1.3)
FACING={1:(-1,0),2:(0,1),3:(1,0)}

def gap(pt,boxes):
    return min((math.hypot(max(0,abs(pt[0]-x)-w),max(0,abs(pt[1]-y)-d))-RADIUS
                for x,y,w,d in boxes),default=9.)

def segment(a,b,boxes):
    n=max(1,math.ceil(math.dist(a,b)/.02))
    return all(gap((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n),boxes)>.012 for i in range(n+1))

def plan(a,b,boxes):
    """4-neighbour A* with footprint inflation, corner checks and exact endpoints."""
    key=lambda p:tuple(round(x/GRID) for x in p)
    pos=lambda k:tuple(round(x*GRID,4) for x in k)
    start,goal=key(a),key(b)
    if not segment(a,pos(start),boxes) or not segment(pos(goal),b,boxes):
        return None
    queue=[(0,0,start)]
    parent={start:None}
    cost={start:0}
    while queue:
        _,g,u=heapq.heappop(queue)
        if u==goal:
            track=[]
            while u is not None:
                track.append(pos(u))
                u=parent[u]
            track.reverse()
            track.append(b)
            return track
        if g!=cost[u]:continue
        for dx,dy in ((0,1),(1,0),(0,-1),(-1,0)):
            v=u[0]+dx,u[1]+dy
            if not (-19<=v[0]<=19 and -17<=v[1]<=21):continue
            if g+1>=cost.get(v,math.inf) or gap(pos(v),boxes)<.04:continue
            h=abs(v[0]-goal[0])+abs(v[1]-goal[1])
            parent[v]=u
            cost[v]=g+1
            heapq.heappush(queue,(g+1+h,g+1,v))
    return None

def estimate(u,v,width,z,fx):
    """90 mm black square, 75 mm below soil. Camera and probe are 90 mm apart."""
    if not all(math.isfinite(n) for n in (u,v,width,z,fx)) or not 20<width<360:
        raise ValueError('Marker outside calibration')
    scale=.09/width
    return ((u-239.5)*scale-.09, z+.065-(v-179.5)*scale+.075,fx*scale)

def offset(pt,forward,along,side=0):
    x,y=forward
    return pt[0]+along*x+side*y,pt[1]+along*y-side*x

class Navigator:
    """A world adapter supplies pose, fresh obstacle geometry, camera and a station cycle."""
    def __init__(self,world):
        self.w=world
        self.visited=set()

    def transit(self,goal):
        for _ in range(12):
            boxes=self.w.boxes()
            path=plan(self.w.xy,goal,boxes)
            if not path:raise RuntimeError("No clear route")
            self.w.mark("Plan",distance=round(sum(map(math.dist,path,path[1:])),2))
            if all(self.w.drive(point,"Transit") for point in path):return
            self.w.mark("Replan")
        raise RuntimeError("Unstable route")

    def run(self):
        if set(self.w.pots)!={1,2,3}:raise RuntimeError("Expected three unique IDs")
        for tag in (2,1,3):
            if tag in self.visited:raise RuntimeError("Duplicate pot")
            w=self.w
            w.tag=tag
            forward=FACING[tag]
            stage=offset(w.pots[tag],forward,-.8)
            self.transit(stage)
            w.face(forward)
            side,soil,depth=w.scan(tag)
            if not (.18<=soil<=.47 and abs(side)<.08 and .37<depth<.53):
                raise RuntimeError("Target outside docking envelope")
            # Camera is 230 mm ahead of robot centre; marker plane is 128 mm from pot centre.
            dock=offset(stage,forward,depth+.230+.128-.451,side)
            w.height(.51)
            if not w.drive(dock,"Dock"):raise RuntimeError("Dock obstructed")
            w.verify(tag,soil)
            w.height(soil+.010)
            w.service(tag,soil)
            self.visited.add(tag)
            w.height(.51)
            if not w.drive(stage,"Retreat"):raise RuntimeError("Retreat obstructed")
        self.w.tag=0
        self.transit(HOME)
        self.w.face((0,1))
        self.w.mark("Complete")

