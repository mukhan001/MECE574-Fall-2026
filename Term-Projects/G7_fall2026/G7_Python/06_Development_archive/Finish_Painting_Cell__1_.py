"""MECE574: build geometry-driven paint programs inside the supplied RoboDK station.
No third-party Python dependencies. Run the macro without arguments to build;
program calls with numeric arguments select a part or switch its spray on/off.
"""
import collections
import csv
import math
import os
from pathlib import Path
import struct
import sys
import tempfile

MACRO = 'Finish_Painting_Cell'
PREFIX = 'MECE574 | '
RADIUS = 35.0  # conservative effective radius, mm; nominal spray radius at TCP=45
PAINT_SPEED = 200.0
TRANSFER_SPEED = 300.0
LIFT = 100.0
SAMPLE_STEP = 5.0


def stl_triangles(path):
    data = Path(path).read_bytes()
    if len(data) >= 84:
        n = struct.unpack_from('<I', data, 80)[0]
        if len(data) == 84 + 50*n:
            return [tuple(tuple(v[j:j+3]) for j in (3,6,9))
                    for v in (struct.unpack_from('<12fH', data, 84+50*i) for i in range(n))]
    vertices = []
    for line in data.decode('ascii', errors='strict').splitlines():
        words = line.split()
        if words and words[0].lower() == 'vertex':
            vertices.append(tuple(map(float, words[1:4])))
    if not vertices or len(vertices)%3:
        raise ValueError('STL has no readable triangles.')
    return [tuple(vertices[i:i+3]) for i in range(0,len(vertices),3)]


def top_geometry(tris):
    # Local +Z is the paint-side normal. Reject malformed/non-planar top faces.
    z = max(p[2] for t in tris for p in t)
    top = []
    for t in tris:
        if all(abs(p[2]-z) <= 0.02 for p in t):
            q = tuple((round(p[0],4),round(p[1],4)) for p in t)
            if abs((q[1][0]-q[0][0])*(q[2][1]-q[0][1])-(q[1][1]-q[0][1])*(q[2][0]-q[0][0])) > 1e-7:
                top.append(q)
    top = list(dict.fromkeys(tuple(sorted(t)) for t in top))
    if not top:
        raise ValueError('No planar +Z top surface found; align the plate local axes or use a flat plate STL.')
    edges = collections.Counter(tuple(sorted((t[j],t[(j+1)%3]))) for t in top for j in range(3))
    if max(edges.values()) > 2:
        raise ValueError('Non-manifold top mesh; repair the STL before painting.')
    graph = collections.defaultdict(list)
    for (a,b), count in edges.items():
        if count == 1:
            graph[a].append(b); graph[b].append(a)
    if not graph or any(len(v)!=2 for v in graph.values()):
        raise ValueError('Top mesh has open/nonconforming boundary edges; weld/repair STL first.')
    unseen = set(graph); loops=[]
    while unseen:
        start = min(unseen); path = [start]; prev = None; cur = start
        while True:
            nxt = min(v for v in graph[cur] if v != prev)
            if nxt == start:
                break
            if nxt in path:
                raise ValueError('Invalid mesh boundary loop.')
            path.append(nxt); prev,cur = cur,nxt
        unseen.difference_update(path)
        # Delete strictly collinear intermediate vertices, never round off corners.
        reduced=[]
        for i,b in enumerate(path):
            a,c = path[i-1],path[(i+1)%len(path)]
            cross=(b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])
            if abs(cross)>1e-6:
                reduced.append(b)
        if len(reduced)>=3: path=reduced
        loops.append(path+[path[0]])
    return top, loops, z


def rotate(p, a):
    c,s=math.cos(a),math.sin(a)
    return (p[0]*c-p[1]*s,p[0]*s+p[1]*c)


def spans_at(loops, y):
    xs=[]
    for loop in loops:
        for (x0,y0),(x1,y1) in zip(loop,loop[1:]):
            if (y0<=y<y1) or (y1<=y<y0):
                xs.append(x0+(y-y0)*(x1-x0)/(y1-y0))
    xs.sort()
    if len(xs)%2: raise ValueError('Odd number of scanline intersections; invalid outline.')
    return [(a,b) for a,b in zip(xs[::2],xs[1::2]) if b-a>1e-5]


def dist(a,b): return math.hypot(a[0]-b[0],a[1]-b[1])


def raster(loops, spacing, degrees=0):
    a=math.radians(degrees)
    rotated=[[rotate(p,a) for p in l] for l in loops]
    ys=[p[1] for l in rotated for p in l]
    lo,hi=min(ys),max(ys)
    n=max(1,math.ceil((hi-lo)/spacing))
    strokes=[]
    for i in range(n):
        y=lo+(i+.5)*(hi-lo)/n
        intervals=spans_at(rotated,y)
        if i%2: intervals=[(b,a) for a,b in reversed(intervals)]
        strokes.extend([[rotate((x,y),-a),rotate((xx,y),-a)] for x,xx in intervals])
    return strokes


def ordered_perimeters(loops, previous):
    result=[]; remaining=[l[:-1] for l in loops]
    while remaining:
        if previous is None: k,j=0,0
        else: _,k,j=min((dist(previous,p),k,j) for k,l in enumerate(remaining) for j,p in enumerate(l))
        loop=remaining.pop(k); loop=loop[j:]+loop[:j]+[loop[j]]
        result.append(loop); previous=loop[-1]
    return result


def route(loops, spacing, angle):
    lines=raster(loops,spacing,angle)
    return lines+ordered_perimeters(loops,lines[-1][-1] if lines else None)


def metrics(paths, speed=PAINT_SPEED):
    on=sum(dist(a,b) for p in paths for a,b in zip(p,p[1:]))
    off=sum(dist(a[-1],b[0]) for a,b in zip(paths,paths[1:]))
    # Linear geometric estimate only, includes 2 approach/retract lifts; not robot timing.
    secs=on/speed+(off+2*LIFT)/TRANSFER_SPEED
    return on,off,secs


def point_segment_distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; den=dx*dx+dy*dy
    t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/den)) if den else 0
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def coverage(loops,paths,step=SAMPLE_STEP):
    # Uniform-grid estimate, plus boundary checks to detect gaps at small corners/holes.
    allp=[p for l in loops for p in l]; lo=min(y for x,y in allp); hi=max(y for x,y in allp)
    segs=[(a,b) for p in paths for a,b in zip(p,p[1:])]
    def covered(p):
        return any(point_segment_distance(p,a,b)<=RADIUS+1e-7 for a,b in segs)
    hits=total=0; y=lo+step/2
    while y<hi:
        for a,b in spans_at(loops,y):
            n=max(1,math.ceil((b-a)/step))
            for i in range(n):
                x=a+(i+.5)*(b-a)/n; total+=1; hits+=covered((x,y))
        y+=step
    edge_hits=edge_total=0
    for l in loops:
        for a,b in zip(l,l[1:]):
            n=max(1,math.ceil(dist(a,b)/step))
            for i in range(n+1):
                t=i/n; edge_total+=1; edge_hits+=covered((a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])))
    return 100*hits/max(total,1),100*edge_hits/max(edge_total,1)


def choose_optimized(loops):
    # 60 mm is below 2*35 mm, with 10 mm conservative footprint overlap.
    candidates=[]
    for spacing in (40,50,60):
        for angle in (0,45,90,135):
            paths=route(loops,spacing,angle)
            candidates.append((metrics(paths)[2],spacing,angle,paths))
    for _,spacing,angle,paths in sorted(candidates,key=lambda c:c[0]):
        cov,edge=coverage(loops,paths)
        if cov>=99.99 and edge>=99.99:
            return paths,spacing,angle
    raise ValueError('No candidate passed the sampled coverage check.')


def fixed_square():
    # Same preprogrammed 200 x 200 reference trajectory every time.
    return route([[(-100,-100),(100,-100),(100,100),(-100,100),(-100,-100)]],35,0)


def plan(loops, mode):
    if mode=='FIXED': return fixed_square(),35,0
    if mode=='ADAPTIVE': return route(loops,35,0),35,0
    return choose_optimized(loops)


def named(rdk,name,kind):
    obj=rdk.Item(name,kind)
    if not obj.Valid() or obj.Name()!=name: raise RuntimeError('Missing station item: '+name)
    return obj


def get_station(rdk,rl):
    robot=named(rdk,'UR10',rl.ITEM_TYPE_ROBOT)
    frame=named(rdk,'workpiece frame',rl.ITEM_TYPE_FRAME)
    gun=next((t for t in robot.Childs() if t.Type()==rl.ITEM_TYPE_TOOL and t.Name()=='Paint gun'),None)
    if gun is None: gun=named(rdk,'Paint_gun_body_only',rl.ITEM_TYPE_TOOL)
    parts=[p for p in frame.Childs() if p.Type()==rl.ITEM_TYPE_OBJECT and 'plate' in p.Name().lower() and not p.Name().startswith(PREFIX)]
    if not parts: raise RuntimeError('Import a flat STL under workpiece frame and include "plate" in its name.')
    return robot,frame,gun,parts


def set_part(rdk,rl,robot,gun,parts,selected):
    for part in parts:
        active=part==selected
        part.setVisible(active)
        for link in range(1,7):
            rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,robot,part,link,0)
        rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,gun,part)
        for other in parts:
            if other!=part: rdk.setCollisionActivePair(rl.COLLISION_OFF,part,other)


def spray(rdk,rl,rm,action):
    if action>=100:
        robot,frame,gun,parts=get_station(rdk,rl)
        part=named(rdk,str(rdk.getParam('MECE574.Part.'+str(action))),rl.ITEM_TYPE_OBJECT)
        set_part(rdk,rl,robot,gun,parts,part)
        rdk.Spray_Clear()
        try: rdk.setSimulationSpeed(1.0)
        except AttributeError: pass
        # Virtual paint TCP is on the surface; nozzle is 200 mm behind it.
        # Circular cross section removes dependence on raster orientation.
        rgb=[0.10,0.76,0.55] if action>=1000 else [0.06,0.55,0.90]
        near=[0,0,-200,5,0,-200,0,5,-200,*rgb,1]
        far=[0,0,50,55,0,50,0,55,50,*rgb,1]
        opts='ELLYPSE PROJECT PARTICLE=SPHERE(3,8) STEP=5x5 RAND=0'
        h=rdk.Spray_Add(gun,part,opts,rm.Mat([near,far]).tr())
        if h is None or h<0: raise RuntimeError('Unable to initialize paint spray.')
        rdk.Spray_SetState(rl.SPRAY_OFF,h); rdk.setParam('MECE574.NewSpray',str(h))
    elif action in (0,1):
        h=rdk.getParam('MECE574.NewSpray')
        if h is None or int(h)<0: raise RuntimeError('Start the program from its first instruction.')
        rdk.Spray_SetState(rl.SPRAY_ON if action else rl.SPRAY_OFF,int(h))
    else: raise ValueError('Unknown spray action.')


def box(x0,x1,y0,y1,z0,z1):
    v=[(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    return [v[i] for a,b,c,d in ((0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)) for i in (a,b,c,a,c,d)]


def layout(rdk,rl,rm,frame,robot,gun,parts):
    # Supplied workpiece frame: X=600, Z=200 mm above base. Fixture bottom Z=-22 locally.
    # Geometry is built in frame coordinates and the existing jig is kept.
    palette={'floor':[.18,.22,.27,1],'steel':[.24,.30,.37,1],'top':[.55,.61,.67,1],
             'yellow':[.97,.66,.08,1],'blue':[.08,.25,.38,1],'white':[.86,.90,.92,1],
             'dark':[.10,.14,.18,1],'green':[.16,.78,.42,1]}
    assemblies=[]
    def add(name, color, boxes):
        name=PREFIX+name
        previous=rdk.Item(name,rl.ITEM_TYPE_OBJECT)
        if previous.Valid() and previous.Name()==name: previous.Delete()
        pts=[p for b in boxes for p in box(*b)]
        obj=rdk.AddShape(rm.Mat([list(p) for p in pts]).tr())
        obj.setName(name); obj.setParent(frame); obj.setPose(rm.eye(4)); obj.setColor(palette[color]); assemblies.append(obj)
        return obj
    add('01 Booth floor','floor',[(-1500,850,-950,950,-225,-201)])
    add('02 Fixture table top','top',[(-220,220,-210,210,-47,-22)])
    add('03 Welded table frame','steel',[(x-22,x+22,y-22,y+22,-200,-47) for x in (-190,190) for y in (-180,180)]+[(-190,190,-195,-165,-165,-140),(-190,190,165,195,-165,-140)])
    # Guard rails on rear and sides, open front for viewing. No barrier in front of robot path.
    add('04 Safety uprights','yellow',[(x-18,x+18,y-18,y+18,-200,740) for x,y in [(-1400,-870),(-650,-870),(100,-870),(760,-870),(-1400,870),(-650,870),(100,870),(760,870),(-1400,0)]])
    add('05 Guard rails','dark',[(-1400,760,y-12,y+12,z,z+24) for y in (-870,870) for z in (160,700)]+[(-1412,-1388,-870,870,z,z+24) for z in (160,700)])
    # High-contrast floor perimeter; avoid under the robot base and fixture.
    add('06 Safety markings','yellow',[(-1470,810,y-7,y+7,-201,-199) for y in (-925,925)]+[(x-7,x+7,-925,925,-201,-199) for x in (-1470,810)])
    add('07 Control cabinet','blue',[(460,730,570,810,-200,330)])
    add('08 Cabinet door and HMI','steel',[(450,460,590,790,-170,300),(442,450,625,745,160,260)])
    add('09 HMI display','dark',[(437,442,638,732,172,248)])
    add('10 Status light','green',[(565,610,670,715,330,380)])
    # The original jaw fixture is below the painting plane; do not duplicate it.
    existing=[p for p in frame.Childs() if p.Type()==rl.ITEM_TYPE_OBJECT and 'fixture' in p.Name().lower() and not p.Name().startswith(PREFIX)]
    if not existing:
        existing=[add('11 Low profile fixture','steel',[(-112,112,-82,82,-22,-10),(-110,-100,-54,54,-10,-3),(100,110,-54,54,-10,-3)])]
    for obj in assemblies+existing:
        for link in range(1,7): rdk.setCollisionActivePair(rl.COLLISION_ON,robot,obj,link,0)
        rdk.setCollisionActivePair(rl.COLLISION_ON,gun,obj)
        rdk.setCollisionActivePair(rl.COLLISION_OFF,robot,obj,0,0)  # stationary base/support contact
        for part in parts: rdk.setCollisionActivePair(rl.COLLISION_OFF,obj,part) # static plate/support contact
        for other in assemblies+existing:
            if obj!=other: rdk.setCollisionActivePair(rl.COLLISION_OFF,obj,other)
    return assemblies


def export_part(part, folder):
    path=Path(folder)/'plate.stl'
    if path.exists(): path.unlink()
    part.Save(str(path))
    if not path.exists(): raise RuntimeError('RoboDK could not export '+part.Name()+' as STL.')
    return stl_triangles(path)


def create_program(rdk,rl,rm,robot,frame,gun,part,paths,top_z,template,seed,code,mode,serial,speed):
    name='MECE574_'+mode+'_'+serial
    old=rdk.Item(name,rl.ITEM_TYPE_PROGRAM)
    if old.Valid() and old.Name()==name: old.Delete()
    fname=name+'_targets'
    oldframe=rdk.Item(fname,rl.ITEM_TYPE_FRAME)
    if oldframe.Valid() and oldframe.Name()==fname: oldframe.Delete()
    ref=rdk.AddFrame(fname,frame); ref.setPose(part.Pose())
    # Retain original taught tool roll, +Z pointing into the plate.
    pose_template=rm.eye(4)*template
    program=rdk.AddProgram(name,robot)
    program.setRunType(rl.PROGRAM_RUN_ON_SIMULATOR)
    program.setPoseFrame(ref); program.setPoseTool(gun); program.setRounding(-1)
    seq=0
    def target(p,z):
        nonlocal seq
        seq+=1; pose=rm.eye(4)*pose_template; pose.setPos([p[0],p[1],z])
        t=rdk.AddTarget(name+'_%03d'%seq,ref,robot); t.setAsCartesianTarget(); t.setJoints(seed); t.setPose(pose); t.setVisible(False)
        return t
    call=rl.INSTRUCTION_CALL_PROGRAM
    program.RunInstruction(MACRO+'(%d)'%code,call)
    program.MoveJ(target(paths[0][0],top_z+LIFT)); program.setSpeed(TRANSFER_SPEED)
    for path in paths:
        program.MoveL(target(path[0],top_z))
        program.setSpeed(speed); program.RunInstruction(MACRO+'(1)',call)
        for p in path[1:]: program.MoveL(target(p,top_z))
        program.RunInstruction(MACRO+'(0)',call); program.setSpeed(TRANSFER_SPEED)
    program.MoveL(target(paths[-1][-1],top_z+LIFT))
    try:
        program.ShowInstructions(False); program.ShowTargets(False)
    except AttributeError: pass
    return program


def build(rdk,rl,rm):
    robot,frame,gun,parts=get_station(rdk,rl)
    square=next((p for p in parts if 'square' in p.Name().lower()),None)
    if square is None: raise RuntimeError('The supplied square reference plate is required for the taught calibration.')
    taught=named(rdk,'pass1_start',rl.ITEM_TYPE_TARGET)
    safe=named(rdk,'pass1_approach',rl.ITEM_TYPE_TARGET)
    template=square.Pose().inv()*taught.Pose(); seed=taught.Joints(); start_joints=safe.Joints()
    # The selected local top plane is Z=0 in the supplied examples.
    if abs(template.Pos()[2])>0.1 or template[2,2]>-0.99:
        raise RuntimeError('The taught virtual paint TCP must be at the top plane and face down.')
    records=[]; programs=[]; rdk.Render(False)
    try:
        layout(rdk,rl,rm,frame,robot,gun,parts)
        for t in rdk.ItemList(rl.ITEM_TYPE_TARGET): t.setVisible(False)
        for old_program in rdk.ItemList(rl.ITEM_TYPE_PROGRAM):
            old_program.setVisible(False)
        rdk.setCollisionActive(rl.COLLISION_ON)
        with tempfile.TemporaryDirectory() as temp:
            for i,part in enumerate(parts):
                top,loops,z=top_geometry(export_part(part,temp)); code=100+i
                rdk.setParam('MECE574.Part.'+str(code),part.Name())
                rdk.setParam('MECE574.Part.'+str(1000+i),part.Name())
                set_part(rdk,rl,robot,gun,parts,part)
                # Always check each case from the original taught configuration.
                cases=['ADAPTIVE','OPTIMIZED']+(['FIXED'] if part==square else [])
                for mode in cases:
                    paths,spacing,angle=plan(loops,mode); cov,edge=coverage(loops,paths)
                    if mode!='FIXED' and min(cov,edge)<99.99: raise RuntimeError('Coverage check failed: '+part.Name())
                    for speed in ([100.,200.] if mode=='ADAPTIVE' else [PAINT_SPEED]):
                        robot.setJoints(start_joints)
                        label=''.join(c if c.isalnum() else '_' for c in part.Name())[:28]
                        serial='%02d_%s_%d'%(i+1,label,speed)
                        profile='teal' if speed==100 else 'blue'
                        spray_code=1000+i if speed==100 else code
                        pr=create_program(rdk,rl,rm,robot,frame,gun,part,paths,z,template,seed,spray_code,mode,serial,speed)
                        paint,travel,estimate=metrics(paths,speed)
                        try:
                            n,seconds,length,ratio,msg=pr.Update(rl.COLLISION_ON, 3600, 5.0, 3.0)
                            status='PASS' if ratio>=.999999 else 'FAIL'
                        except Exception as e:
                            n=seconds=length=ratio=''; msg=str(e); status='ERROR'
                        records.append([part.Name(),pr.Name(),mode,spacing,angle,speed,profile,len(paths),round(paint,2),round(travel,2),round(cov,3),round(edge,3),round(estimate,3),n,seconds,length,ratio,status,msg])
                        pr.setVisible(False)
                        programs.append((pr,part,status))
        # Prefer an irregular optimized case as the presentation default.
        ready=next(((p,part) for p,part,status in programs if status=='PASS' and 'OPTIMIZED' in p.Name() and 'irregular' in part.Name().lower()),None)
        if ready is None: ready=next(((p,part) for p,part,status in programs if status=='PASS' and 'OPTIMIZED' in p.Name()),None)
        set_part(rdk,rl,robot,gun,parts,ready[1] if ready else square)
        robot.setJoints(start_joints)
        rdk.Spray_Clear()
        # Preserve the original station by saving to a new file.
        try: directory=Path(str(rdk.getParam('PATH_OPENSTATION')))
        except Exception: directory=Path.home()
        if directory.is_file() or directory.suffix.lower()=='.rdk': directory=directory.parent
        if not directory.is_dir(): directory=Path.home()
        outfile=directory/'MECE574_Adaptive_Painting_COMPLETED.rdk'
        if outfile.exists():
            outfile=directory/'MECE574_Adaptive_Painting_COMPLETED_rebuilt.rdk'
        results=outfile.with_suffix('.csv')
        with results.open('w',newline='',encoding='utf-8') as f:
            w=csv.writer(f);w.writerow(['part','program','case','max_spacing_mm','raster_angle_deg','paint_speed_mm_s','simulated_paint_color','paint_paths','paint_distance_mm','transfer_distance_mm','sampled_coverage_pct','edge_coverage_pct','ideal_linear_time_s','valid_instructions','RoboDK_cycle_s','RoboDK_distance_mm','valid_ratio','collision_kinematics','RoboDK_message']);w.writerows(records)
        rdk.Render(True)
        try: rdk.FitAll()
        except AttributeError: pass
        rdk.Save(str(outfile))
        failures=[p.Name() for p,part,status in programs if status!='PASS']
        msg='Saved '+str(outfile)+'\nValidation CSV: '+str(results)+'\n'+str(len(programs)-len(failures))+'/'+str(len(programs))+' programs passed RoboDK Update.'
        if ready: msg+='\nPresentation program: '+ready[0].Name()
        if failures: msg+='\nDo not run failed programs: '+', '.join(failures)
        rdk.ShowMessage(msg,True)
    finally:
        robot.setJoints(start_joints); rdk.Render(True)


def main():
    from robodk import robolink as rl, robomath as rm
    rdk=rl.Robolink()
    if rdk.RunMode()!=rl.RUNMODE_SIMULATE: raise RuntimeError('Simulation mode only; not for a physical robot.')
    try:
        if len(sys.argv)>1: spray(rdk,rl,rm,int(sys.argv[1]))
        else: build(rdk,rl,rm)
    except Exception as exc:
        rdk.ShowMessage('MECE574: '+str(exc),True); raise

if __name__=='__main__': main()
