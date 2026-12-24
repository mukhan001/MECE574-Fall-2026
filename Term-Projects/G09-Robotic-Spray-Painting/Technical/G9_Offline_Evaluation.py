import numpy as np,json,math, pathlib
from scipy.spatial.transform import Rotation
P=pathlib.Path(__file__).resolve().parent
G=json.load(open(P/'G9_Phase3_Edge_Optimized_Trajectories.json'))
mesh=json.load(open(P/'Mirror_Housing_mesh.json'))
V=np.array(mesh['vertices']); F=np.array(mesh['faces'])[mesh['paintable_face_indices']]; tri=V[F]; ctr=tri.mean(1); n=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]); area=np.linalg.norm(n,axis=1)/2; n/=2*area[:,None]
alpha=np.array([np.pi/2,0,0,np.pi/2,-np.pi/2,0])
def mat(q):
    T=np.eye(3); A=[]; D=[]; axes=[]; pos=[]
    for t,r in zip(np.deg2rad(q[:6]),alpha):
        c,s=np.cos(t),np.sin(t); C,S=np.cos(r),np.sin(r)
        axes.append(T[:,2].copy()); D.append(T[:,2].copy()); A.append(T@np.array([c,s,0.]))
        T=T@np.array([[c,-s*C,s*S],[s,c*C,-c*S],[0,S,C]])
    return T,np.column_stack(A+D+[T[:,2]]),np.array(axes)
def world(q,g,roll):
    c,s=np.cos(np.deg2rad(q[6])),np.sin(np.deg2rad(q[6])); W=np.array([[c,-s,0,750],[s,c,0,0],[0,0,1,501.2],[0,0,0,1]])
    H=W@np.array(g['pose'])
    r=np.deg2rad(roll); c,s=np.cos(r),np.sin(r)
    H[:3,:3]=H[:3,:3]@np.array([[c,-s,0],[s,c,0],[0,0,1]])
    return H
data={}
for strat in ['indexed','synchronized']:
    plan=json.load(open(P/f'G9_Elevated_V7_{strat}_Plan.json'))
    cycle=json.load(open(P/f'G9_Elevated_V7_{strat}_Cycle.json'))
    data[strat]=[(np.array(w['joints']),world(w['joints'],g,pa['roll_deg']),g) for pa,gp in zip(plan['passes'],G['passes']) for w,g in zip(pa['waypoints'],gp['samples'])]
# Fit only standard UR10 parameters d1,a2,a3,d4,d5,d6+120, from indexed plan target poses. Validate independently against sync planned poses.
inds=[6,1,2,9,10,11] # d1,a2,a3,d4,d5,d6 plus tool fixed
X=[];Y=[]
for q,h,g in data['indexed']:
    R,A,_=mat(q); X.append(A[:,inds]);Y.append(h[:3,3]-120*A[:,12])
coef=np.linalg.lstsq(np.concatenate(X),np.concatenate(Y),rcond=None)[0]
print('fitted',coef)
# use nearest conventional dimensions to minimize overfit, precision consistent
coef=np.round(coef,1)
print('rounded',coef)
a=np.zeros(6);d=np.zeros(6);d[0],a[1],a[2],d[3],d[4],d[5]=coef
def fk(q, jac=False):
    T=np.eye(4); axes=[];orig=[]
    for t,l,z,r in zip(np.deg2rad(q[:6]),a,d,alpha):
        c,s=np.cos(t),np.sin(t);C,S=np.cos(r),np.sin(r);axes.append(T[:3,2].copy());orig.append(T[:3,3].copy())
        T=T@np.array([[c,-s*C,s*S,l*c],[s,c*C,-c*S,l*s],[0,S,C,z],[0,0,0,1]])
    T[:3,3]+=120*T[:3,2]
    if not jac:return T
    J=np.array([np.r_[np.cross(w,T[:3,3]-o)/1000,w] for w,o in zip(axes,orig)]).T
    return T,np.linalg.svd(J,compute_uv=False)[-1]
res={}
for strat, rows in data.items():
    poserr=[];angerr=[];sig=[];stand=[];hits=np.zeros(len(ctr),bool); cov=[]
    for i,(q,h,g) in enumerate(rows):
        t,sv=fk(q,True);sig.append(sv)
        poserr.append(np.linalg.norm(t[:3,3]-h[:3,3])); angerr.append(np.rad2deg(Rotation.from_matrix(t[:3,:3]@h[:3,:3].T).magnitude()))
        th=np.deg2rad(q[6]);c,s=np.cos(th),np.sin(th); rot=np.array([[c,-s,0],[s,c,0],[0,0,1]])
        tcp=rot.T@(t[:3,3]-[750,0,501.2]); z=rot.T@t[:3,2]
        stand.append(abs(np.linalg.norm(tcp-np.array(g['surface_mm']))-150))
        rel=ctr-tcp; depth=rel@z; radial=np.linalg.norm(rel-depth[:,None]*z,axis=1)
        hits |= (depth>0)&(depth<=210)&(radial<=depth/6)&((n@z)<0)
        if i%19==18:cov.append(float(100*area[hits].sum()/area.sum()))
    cycle=json.load(open(P/f'G9_Elevated_V7_{strat}_Cycle.json'))
    q0=np.array([0,-90,-90,0,90,0,0]); q=q0.copy(); travel=np.zeros(7); spray=np.zeros(7); t_all=t_paint=0.;nmove=0
    samples=0; min_sigma=1e9; near=0; paint_min_sigma=1e9; paint_near=0; paint_samples=0
    def process(seq, painting=False):
        global q,travel,spray,t_all,t_paint,nmove,samples,min_sigma,near,paint_min_sigma,paint_near,paint_samples
        for b in seq:
            b=np.array(b);delta=abs(b-q);travel+=delta;dt=max(delta/np.array([30]*6+[20]));t_all+=dt;nmove+=1
            if painting:spray+=delta;t_paint+=dt
            steps=max(1,math.ceil(delta.max()/2))
            for i in range(1,steps+1):
                _,sv=fk(q+(b-q)*i/steps,True);min_sigma=min(min_sigma,sv);near+=sv<.01;samples+=1
                if painting:paint_min_sigma=min(paint_min_sigma,sv);paint_near+=sv<.01;paint_samples+=1
            q=b
    for cmd in cycle['commands']:
        process(cmd['transfer']);process(cmd['painting'][1:],True)
    process(cycle['return'])
    r=dict(passes=32,waypoints=608,painting_segments=576,commands=nmove,waypoint_pos_mean=float(np.mean(poserr)),waypoint_pos_max=float(np.max(poserr)),waypoint_orientation_mean=float(np.mean(angerr)),waypoint_orientation_max=float(np.max(angerr)),waypoint_standoff_mean=float(np.mean(stand)),waypoint_standoff_max=float(np.max(stand)),waypoint_sigma_min=float(np.min(sig)),sampled_sigma_min=float(min_sigma),near_singular_sample_count=int(near),sample_count=samples,paint_sample_count=paint_samples,paint_sample_sigma_min=float(paint_min_sigma),paint_near_singular_samples=int(paint_near),coverage_percent=float(cov[-1]),covered_triangles=int(hits.sum()),paintable_area_mm2=float(area.sum()),coverage_history=cov,time_model_s=t_all,paint_time_model_s=t_paint,travel=travel.tolist(),paint_travel=spray.tolist(),calibrated_model_parameters=coef.tolist())
    res[strat]=r; print(strat,{k:v for k,v in r.items() if k!='coverage_history'})
json.dump(res,open(P/'G9_Corrected_Offline_Evaluation.json','w'),indent=2)
