# Replays the two-robot timeline in RoboDK and checks collisions pair by pair (tool map is incomplete in RDK.Collisions()).
import json, sys, math, collections
from lab_station import *
import lab_sim as Z
RDK=Robolink(); J=Z.J
R={n:RDK.Item(n,ITEM_TYPE_ROBOT) for n in ("R1","R2")}; T={n:RDK.Item(n+" gripper") for n in R}
OBJ=[o for o in RDK.ItemList(ITEM_TYPE_OBJECT) if not any(w in o.Name() for w in ("holes","Labels","marking","floor","legs","trim","screen","stripe"))]
for o in list(OBJ):
    if o.Name() in("probe","R1 gripper body"): o.Delete(); OBJ.remove(o)
RDK.setCollisionActive(COLLISION_ON)
import scene as G
f=S+"/probe_tube.stl"; t_=G.tube(); open(f,"w").write("solid s\n"+"".join("facet normal 0 0 0\nouter loop\n"+"".join("vertex %.2f %.2f %.2f\n"%tuple(q) for q in t)+"endloop\nendfacet\n" for p in t_.values() for t in p)+"endsolid s\n")
TB=RDK.AddFile(f); TB.setName("probe")
TO=[o for o in OBJ if any(w in o.Name() for w in ("Scanner","Analyzer body","lid","Centrifuge C1","Centrifuge C2","PC"))]
def held(n):   # the tube carried at the TCP
    q=R[n].Joints(); TB.setPoseAbs(R[n].Parent().PoseAbs()*R[n].SolveFK(q)*T[n].PoseTool()*rotx(pi)*transl(0,0,-115))
    o="R2" if n=="R1" else "R1"
    return [(n+" tube",x.Name()) for x in TO+[R[o],T[o]] if RDK.Collision(TB,x)]
def hits():
    h=[]
    if RDK.Collisions(): h+=[tuple(sorted(x.Name() for x in p[:2])) for p in RDK.CollisionPairs()]
    for n in R:
        h+=[(n+" gripper",o.Name()) for o in OBJ if RDK.Collision(T[n],o)]
    for a,b in ((T["R1"],T["R2"]),(T["R1"],R["R2"]),(R["R1"],T["R2"]),(R["R1"],R["R2"])):
        if RDK.Collision(a,b): h.append((a.Name(),b.Name()))
    return [x for x in h if 'probe' not in x]
# negative controls
R["R2"].setJoints(J["R2:STAT0"][0]); j=list(J["R1:BUF0"][1]); j[1]+=12; R["R1"].setJoints(j); assert hits(),"control 1"
R["R1"].setJoints(J["R1:C1_0"][0]); R["R2"].setJoints(J["R2:C1_4"][0]); assert hits(),"control 2"
print("negative controls caught")
bad=[]
for k,(a,g) in [e for e in J.items() if not (":IN" in e[0] and sys.argv[1:2] and sys.argv[1] in Z.JR)]+[("R1:"+k,v) for k,v in Z.JR.get(sys.argv[1] if len(sys.argv)>1 else "1",{}).items() if k.startswith("IN")]:
    n=k[:2]; o="R2" if n=="R1" else "R1"; R[o].setJoints(J["R1:SCAN" if o=="R1" else "R2:STAT0"][0])
    for q in (a,g):
        R[n].setJoints(q); h=hits()
        if h: bad.append((k,h))
print("static target poses",2*len(J),"colliding",len(bad),bad[:6])
def tri(x): return 2*x*x if x<.5 else 1-2*(1-x)**2
def at(log,n,t,d):
    q=d
    for s,e,r,act,a,b,k in log[n]:
        if t<s: break
        x=min(1,(t-s)/max(e-s,1e-9)); 
        if act=="MoveJ": f=tri(x)
        else: f=tri(min(1,2*x)) if x<.5 else tri(max(0,2-2*x))
        q=[u+(v-u)*f for u,v in zip(a,b)]
    return q
for m in sys.argv[2:]:
    s=Z.make(int(sys.argv[1]),m); log={n:[l for l in s.log if l[2]==n] for n in R}; t=0; N=0; C=collections.Counter(); first={}
    while t<s.now:
        act=[l for l in s.log if l[0]<=t<=l[1]]
        if act:
            for n in R: R[n].setJoints(at(log,n,t,Z.J["R1:SCAN" if n=="R1" else "R2:STAT0"][0]))
            N+=1
            hh=hits()+[x for l in act if l[3]=='MoveJ' for x in held(l[2])]
            for h in set(hh): C[h]+=1; first.setdefault(h,(round(t,1),[(l[2],l[3],l[6]) for l in act]))
        t+=.2
    print(m,"samples",N,"colliding pairs",dict(C)); [print("   ",h,f) for h,f in first.items()]
RDK.setCollisionActive(COLLISION_OFF)

TB.Delete()
