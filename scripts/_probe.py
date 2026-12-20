import math, sys, time
from hapso.params import load_params
from hapso.env.campus import load_campus, crop_corridor, route_endpoints
from hapso.search.hybrid_astar import HybridAStar
P=load_params(); full,cps,_=load_campus()
pairs=[tuple(map(int,a.split('-'))) for a in sys.argv[1:]] or [(0,1),(0,45),(45,23),(1,4)]
for a,b in pairs:
    A,B=cps[a],cps[b]
    gm=crop_corridor(full,[(A.x,A.y),(B.x,B.y)],30)
    ep=route_endpoints(gm,P,(A.x,A.y),(B.x,B.y))
    if ep is None: print(a,b,'no endpoints'); continue
    s,g,hh=ep
    r=HybridAStar(P,gm).search(s,g,heuristic=hh,max_expansions=60000)
    print(a,b,'dist',round(math.dist(s[:2],g[:2]),1),r.success,r.reason,r.expansions,round(r.time,1),'s cost',round(r.cost,1),flush=True)
