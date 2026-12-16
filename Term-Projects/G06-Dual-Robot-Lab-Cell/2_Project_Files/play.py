# RUN THIS: builds the lab station in RoboDK and plays a scenario with moving tubes.
#   python3 play.py [S1|S2|S3|S1F|S2F|S3F|S3_nocorr] [seed] [speed] [frame_dir]
# With frame_dir the scene is advanced in fixed steps and every frame is saved as an image (for the video).
import sys, os, json, time, lab_sim as Z, scene as G
from lab_station import *
mode=sys.argv[1] if len(sys.argv)>1 else "S3"; seed=int(sys.argv[2]) if len(sys.argv)>2 else 3; SPEED=float(sys.argv[3]) if len(sys.argv)>3 else 6
REC=sys.argv[4] if len(sys.argv)>4 else None; FPS=20
RDK,R,T,P=build(seed if Z.CASES.get(mode,(0,0,False))[2] else 1); s=Z.make(seed,mode)
if REC:                                       # fixed camera, no frame axes in the recording
    import view; RDK.setViewPose(view.look(**view.VIEW))
    for n in R: R[n].setVisible(True, False); T[n].setVisible(True, False)
log={n:[l for l in s.log if l[2]==n] for n in R}
def stl_file(n,t):
    f=os.path.join(S,n+".stl"); open(f,"w").write("solid s\n"+"".join("facet normal 0 0 0\nouter loop\n"+"".join("vertex %.2f %.2f %.2f\n"%tuple(q) for q in x)+"endloop\nendfacet\n" for x in t)+"endsolid s\n"); return f
F={k:stl_file("tube_"+k,v) for k,v in G.tube().items()}
COL={"glass":[.86,.93,.97,1],"blood":[.62,.05,.08,1]}; PAL=[[.5,.2,.65,1],[.1,.6,.3,1],[.1,.35,.85,1]]
def tube(name,cap,xy):
    f=RDK.AddFrame(name)
    for k in F: o=RDK.AddFile(F[k],f); o.setName(k); o.setColor(COL.get(k,cap))
    f.setPoseAbs(transl(xy[0],xy[1],0)); f.setVisible(False,False); return f
RDK.Render(False); loc={}; arr={}
for x in s.S:
    f=tube(f"Tube {x['id']+1}"+(" STAT" if x["stat"] else ""),[.9,.1,.1,1] if x["stat"] else PAL[x["id"]%3],P[f"IN{x['id']}"][1]); loc[f"IN{x['id']}"]=f; arr[x["id"]]=(x["t"],f)
    for c in f.Childs(): c.setVisible(False)
BAL=lambda i:tube(f"Balance {Z.DMASS[i]:.0f} g",[.55,.55,.58,1],P[f"DUMIN{i}"][1])
for i in range(4): f=BAL(i); [c.setVisible(True) for c in f.Childs()]; loc[f"DUMIN{i}"]=f
RDK.Render(True); tri=lambda x:2*x*x if x<.5 else 1-2*(1-x)**2
idx={n:0 for n in R}; held={n:None for n in R}; done=set(); q={n:Z.J["R1:SCAN" if n=="R1" else "R2:STAT0"][0] for n in R}; t=0; w0=time.time()
def tcp(n): return (R[n].Parent().PoseAbs()*R[n].SolveFK(q[n])*T[n].PoseTool()).Pos()
def show(f): [c.setVisible(True) for c in f.Childs()]
moved=0; frames=[]
if REC: os.makedirs(REC,exist_ok=True)
while t<s.now+1:
    t=len(frames)*SPEED/FPS if REC else (time.time()-w0)*SPEED
    for i,(ta,f) in list(arr.items()):
        if t>=ta: show(f); del arr[i]
    for n in R:
        L=log[n]
        while idx[n]<len(L) and t>=L[idx[n]][0]:
            a0,e,r,act,a,b,k=L[idx[n]]; x=min(1,(t-a0)/max(e-a0,1e-9)); f=tri(x) if act=="MoveJ" else tri(min(1,2*x)) if x<.5 else tri(2-2*x)
            q[n]=[u+(v-u)*f for u,v in zip(a,b)]
            if act!="MoveJ" and x>=.5 and (n,idx[n]) not in done:
                done.add((n,idx[n]))
                if act=="pick":
                    held[n]=loc.pop(k,None); moved+=held[n] is not None
                    if k.startswith("DUMIN"): f=BAL(int(k[5:])); [c.setVisible(True) for c in f.Childs()]; loc[k]=f   # operator refills the balance rack
                elif act=="place" and held[n] is not None: held[n].setPoseAbs(transl(P[k][1][0],P[k][1][1],0)); loc[k]=held[n]; held[n]=None
            if x>=1: idx[n]+=1
            else: break
        R[n].setJoints(q[n])
        if held[n] is not None: p=tcp(n); held[n].setPoseAbs(transl(p[0],p[1],p[2]-115))
    msg=dict(t=t,delivered=sum(1 for k in loc if k.startswith(('ANA','STAT'))),exception=sum(k.startswith("REJ") for k in loc),events=[e for e in s.events if e[0]<=t][-3:],state={c:v["state"] for c,v in s.C.items()})
    RDK.ShowMessage(f"{mode}  t = {t:.0f} s   delivered {msg['delivered']} / {len(s.done)}",False)
    if REC: RDK.Command("Snapshot",os.path.join(REC,f"f{len(frames):05d}.png")); frames.append(msg)
    else: time.sleep(.02)
if REC: json.dump(dict(mode=mode,seed=seed,speed=SPEED,fps=FPS,total=len(s.done),frames=frames),open(os.path.join(REC,"frames.json"),"w"))
print("finished", mode, "tube pick-ups:",moved,"of",sum(l[3]=="pick" for l in s.log),"| at analyzer/STAT:",sum(1 for k in loc if k.startswith(("ANA","STAT"))),"expected",len(s.done),"| exception:",sum(k.startswith("REJ") for k in loc),"expected",sum(x.get("why")!="grasp" for x in s.rej))
