
"""G9 Phase 3: geometry-based surface passes for the Phase 2 structured STL mesh.
All positions in mm, in Workpiece_Frame. No robot movement or external packages.
"""
import json
import math
from pathlib import Path

STANDOFF = 150.0
FOOTPRINT = 50.0
TARGET_OVERLAP = 0.5
MAX_PASS_SPACING = FOOTPRINT * (1-TARGET_OVERLAP)
N, M = 72, 24


def add(a,b): return [x+y for x,y in zip(a,b)]
def sub(a,b): return [x-y for x,y in zip(a,b)]
def scale(a,s): return [x*s for x in a]
def dot(a,b): return sum(x*y for x,y in zip(a,b))
def cross(a,b): return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
def norm(a): return math.sqrt(dot(a,a))
def unit(a):
    n=norm(a)
    assert n>1e-10, 'Degenerate vector'
    return scale(a,1/n)
def angle(a,b): return math.degrees(math.acos(max(-1.,min(1.,dot(unit(a),unit(b))))))
def idx(j,i): return 0 if j==0 else 1+(j-1)*N+i%N


def generate(mesh):
    v=mesh['vertices']; f=mesh['faces']; ids=mesh['paintable_face_indices']
    assert mesh['units']=='mm' and len(v)==1+N*M+1
    assert len(ids)==N*(2*M-1) and len(f)==2*N*M
    accum=[[0.,0.,0.] for _ in v]
    adjacency=[set() for _ in v]
    area=0.

    for k in ids:
        a,b,c=f[k]
        raw=cross(sub(v[b],v[a]),sub(v[c],v[a]))
        area+=norm(raw)/2
        for i,j,l in ((a,b,c),(b,c,a),(c,a,b)):
            accum[i]=add(accum[i],raw)
            adjacency[i].update((j,l))

    initial={i:unit(a) for i,a in enumerate(accum) if norm(a)>1e-10}
    assert initial[0][2]>.9, 'Unexpected inward mesh winding'

    # Area-weighted normals and local smoothing
    normals={}
    for i,n in initial.items():
        near=scale([sum(initial[j][k] for j in adjacency[i]) for k in range(3)],1/len(adjacency[i]))
        normals[i]=unit(add(scale(n,.8),scale(near,.2)))

    # Automatic cross-pass spacing
    steps=[max(norm(sub(v[idx(j,i)],v[idx(j-1,i)])) for i in range(N)) for j in range(1,M+1)]
    rings=[2]
    assert sum(steps[:2]) <= FOOTPRINT/2

    while rings[-1]<M:
        j=rings[-1]
        k=j+1
        while k<M and sum(steps[j:k+1])<=MAX_PASS_SPACING:
            k+=1
        assert sum(steps[j:k])<=MAX_PASS_SPACING
        rings.append(k)

    gaps=[sum(steps[a:b]) for a,b in zip(rings,rings[1:])]
    paths=[]

    for sector in range(4):
        for ri,j in enumerate(rings):
            indices=list(range(sector*N//4,(sector+1)*N//4+1))
            if ri%2:
                indices.reverse()

            samples=[]

            for i in indices:
                vi=idx(j,i)
                p=list(v[vi])
                n=normals[vi]
                tcp=add(p,scale(n,STANDOFF))
                z=scale(n,-1)

                tangent=sub(v[idx(j,i+1)],v[idx(j,i-1)])
                x=unit(sub(tangent,scale(z,dot(tangent,z))))
                y=unit(cross(z,x))
                x=unit(cross(y,z))

                pose=[[x[k],y[k],z[k],tcp[k]] for k in range(3)]+[[0.,0.,0.,1.]]

                samples.append({
                    'vertex_index':vi,
                    'surface_mm':p,
                    'normal_out':n,
                    'tcp_mm':tcp,
                    'tool_z':z,
                    'pose':pose,
                    'azimuth_deg':360*i/N
                })

            paths.append({
                'pass_id':len(paths)+1,
                'sector':sector,
                'ring':j,
                'samples':samples
            })

    all_s=[s for p in paths for s in p['samples']]

    dist_err=max(
        abs(norm(sub(s['tcp_mm'],s['surface_mm']))-STANDOFF)
        for s in all_s
    )

    normal_err=max(
        abs(norm(s['normal_out'])-1)
        for s in all_s
    )

    align_err=max(
        angle(s['tool_z'],sub(s['surface_mm'],s['tcp_mm']))
        for s in all_s
    )

    max_step=max(
        norm(sub(a['surface_mm'],b['surface_mm']))
        for p in paths
        for a,b in zip(p['samples'],p['samples'][1:])
    )

    max_turn=max(
        angle(a['normal_out'],b['normal_out'])
        for p in paths
        for a,b in zip(p['samples'],p['samples'][1:])
    )

    length=sum(
        norm(sub(a['tcp_mm'],b['tcp_mm']))
        for p in paths
        for a,b in zip(p['samples'],p['samples'][1:])
    )

    stats={
        'paintable_area_mm2':area,
        'ring_indices':rings,
        'passes':len(paths),
        'waypoints':len(all_s),
        'maximum_cross_pass_spacing_mm':max(gaps),
        'maximum_along_pass_spacing_mm':max_step,
        'cap_to_first_ring_upper_bound_mm':sum(steps[:2]),
        'nominal_min_overlap_fraction':1-max(gaps)/FOOTPRINT,
        'max_normal_unit_error':normal_err,
        'max_design_standoff_error_mm':dist_err,
        'max_design_alignment_error_deg':align_err,
        'max_normal_step_deg':max_turn,
        'tcp_painting_length_mm':length
    }

    assert dist_err<1e-8
    assert normal_err<1e-8
    assert align_err<1e-4
    assert max(gaps)<=MAX_PASS_SPACING
    assert max_step<FOOTPRINT/2

    return {
        'units':'mm',
        'reference_frame':'Workpiece_Frame',
        'tool_axis_convention':'local +Z points toward surface',
        'stand_off_mm':STANDOFF,
        'footprint_diameter_mm':FOOTPRINT,
        'target_overlap_fraction':TARGET_OVERLAP,
        'statistics':stats,
        'passes':paths
    }


def visualize(data):
    from robodk.robolink import (
        Robolink,
        ITEM_TYPE_FRAME,
        ITEM_TYPE_OBJECT,
        PROJECTION_NONE,
        RUNMODE_SIMULATE
    )
    from robodk.robomath import Mat, eye

    RDK=Robolink()
    RDK.setRunMode(RUNMODE_SIMULATE)

    frame=RDK.Item('Workpiece_Frame',ITEM_TYPE_FRAME)
    part=RDK.Item('Mirror_Housing',ITEM_TYPE_OBJECT)

    assert frame.Valid() and part.Valid(), 'Phase 2 station not open'

    RDK.Render(False)

    try:
        for name, is_tcp, color in [
            ('G9_Surface_Passes',False,[0.1,0.85,0.9,1]),
            ('G9_TCP_Passes',True,[1.,0.65,0.1,1])
        ]:

            old=RDK.Item(name,ITEM_TYPE_OBJECT)

            if old.Valid():
                old.Delete()

            obj=None

            for p in data['passes']:
                rows=[]

                for s in p['samples']:
                    pos=s['tcp_mm'] if is_tcp else add(
                        s['surface_mm'],
                        scale(s['normal_out'],.6)
                    )

                    rows.append(pos+s['normal_out'])

                points=Mat(rows).tr()

                if obj is None:
                    obj=RDK.AddCurve(
                        points,
                        projection_type=PROJECTION_NONE
                    )
                    assert obj.Valid(), 'Curve import failed'
                else:
                    RDK.AddCurve(
                        points,obj,True,PROJECTION_NONE
                    )

            obj.setName(name)
            obj.setParent(frame)
            obj.setPose(eye(4))
            obj.setColor(color)
            obj.setVisible(not is_tcp)

            assert obj.Parent().Name()==frame.Name()

    finally:
        RDK.Render(True)


def main():
    folder=Path.home()/'G9_3D_Spray_Painting_assets'

    mesh=json.loads(
        (folder/'Mirror_Housing_mesh.json').read_text(
            encoding='utf-8'
        )
    )

    data=generate(mesh)

    out=folder/'G9_Phase3_Trajectories.json'

    out.write_text(
        json.dumps(data,indent=2),
        encoding='utf-8'
    )

    print('='*54)
    print('G9 - PHASE 3 AUTOMATIC 3D TRAJECTORIES')
    print('Spray distance (mm):',STANDOFF)
    print('Assumed footprint diameter (mm):',FOOTPRINT)

    for key,value in data['statistics'].items():
        print(key+':',round(value,6) if isinstance(value,float) else value)

    print('Saved:',out)
    print('GEOMETRY VERIFICATION: PASS')

    visualize(data)

    print('ROBODK CURVE IMPORT: PASS')
    print('PHASE 3 GEOMETRY COMPLETE - IK AND MOTION NOT TESTED')
    print('='*54)


if __name__=='__main__':
    main()
