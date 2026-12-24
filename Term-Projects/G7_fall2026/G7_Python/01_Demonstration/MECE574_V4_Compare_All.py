from robodk import robolink as rl, robomath as rm
PREFIX = 'MECE574 | '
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
        opts='ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.2) STEP=9x9 RAND=0'
        h=rdk.Spray_Add(gun,part,opts,rm.Mat([near,far]).tr())
        if h is None or h<0: raise RuntimeError('Unable to initialize paint spray.')
        rdk.Spray_SetState(rl.SPRAY_OFF,h); rdk.setParam('MECE574.NewSpray',str(h))
    elif action in (0,1):
        h=rdk.getParam('MECE574.NewSpray')
        if h is None or int(h)<0: raise RuntimeError('Start the program from its first instruction.')
        rdk.Spray_SetState(rl.SPRAY_ON if action else rl.SPRAY_OFF,int(h))
    else: raise ValueError('Unknown spray action.')



import csv, re, time
from pathlib import Path

def cases(rdk):
    return sorted((p for p in rdk.ItemList(rl.ITEM_TYPE_PROGRAM) if p.Name().startswith(('MECE574_FIXED_', 'MECE574_ADAPTIVE_', 'MECE574_OPTIMIZED_'))), key=lambda p:p.Name())

def selected_code(p):
    for i in range(p.InstructionCount()):
        d=p.setParam(i)
        if isinstance(d,dict):
            m=re.search(r'MECE574_(?:V4_)?Select_Part_(\d+)',str(d.get('Code',''))+' '+str(d.get('Name','')))
            if m: return int(m.group(1))
    raise RuntimeError('Part selection missing: '+p.Name())

def verify(rdk,robot,gun,parts,p,home):
    code=selected_code(p)
    part=named(rdk,str(rdk.getParam('MECE574.Part.'+str(code))),rl.ITEM_TYPE_OBJECT)
    set_part(rdk,rl,robot,gun,parts,part)
    robot.setJoints(home) # simulation-only independent test starting pose
    n,t,d,ratio,msg=p.Update(rl.COLLISION_ON,3600,5.0,3.0)
    ok=ratio>=0.999999 and n>0
    return [p.Name(),part.Name(),code,n,t,d,ratio,'PASS' if ok else 'FAIL',msg]

def choose(programs,mode,part):
    for p in programs:
        s=p.Name().lower()
        if ('_'+mode.lower()+'_') in s and part in s and s.endswith('_200'): return p
    raise RuntimeError('Missing '+mode+' '+part+' 200 mm/s case')

def run(mode):
    rdk=rl.Robolink()
    if rdk.RunMode()!=rl.RUNMODE_SIMULATE: raise RuntimeError('Simulation only')
    robot,frame,gun,parts=get_station(rdk,rl)
    programs=cases(rdk)
    if not programs or robot.Busy() or any(p.Busy() for p in programs): raise RuntimeError('Stop all robot programs first.')
    home=named(rdk,'pass1_approach',rl.ITEM_TYPE_TARGET).Joints()
    original=robot.Joints()
    rdk.setCollisionActive(rl.COLLISION_ON)
    if mode=='compare':
        rows=[]; rdk.Spray_Clear(); rdk.Render(False)
        try:
            for p in programs:
                try: rows.append(verify(rdk,robot,gun,parts,p,home))
                except Exception as exc: rows.append([p.Name(),'','','','','','','ERROR',str(exc)])
        finally:
            robot.setJoints(original)
            target=next((x for x in parts if 'irregular' in x.Name().lower()),parts[0])
            set_part(rdk,rl,robot,gun,parts,target); rdk.Render(True)
        folder=Path.home()/'MECE574_Results'; folder.mkdir(exist_ok=True)
        path=folder/'V4_RoboDK_Comparison.csv'
        with path.open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f); w.writerow(['Program','Part','Paint profile code','Valid instructions','RoboDK estimated cycle time (s)','RoboDK path length (mm)','Valid ratio','Collision/kinematics result','Message']); w.writerows(rows)
        rdk.ShowMessage(str(sum(r[7]=='PASS' for r in rows))+'/'+str(len(rows))+' programs passed. Results: '+str(path),True)
    else:
        # Same square geometry for fair fixed/adaptive/optimized comparison,
        # then different geometries to demonstrate adaptation. Reset between independent trials.
        sequence=[choose(programs,'fixed','square'),choose(programs,'adaptive','square'),choose(programs,'optimized','square'),choose(programs,'optimized','plate_200x240'),choose(programs,'optimized','irregular')]
        for p in sequence:
            result=verify(rdk,robot,gun,parts,p,home)
            if result[7]!='PASS': raise RuntimeError('Demo stopped: '+p.Name()+' failed path check. '+str(result[-1]))
        try:
            for p in sequence:
                rdk.Spray_Clear(); robot.setJoints(home)
                rdk.ShowMessage('Demonstration: '+p.Name(),False)
                if p.RunCode()<=0: raise RuntimeError('Program did not start: '+p.Name())
                p.WaitFinished()
                time.sleep(1.5)
        finally: rdk.Spray_SetState(rl.SPRAY_OFF)
        rdk.ShowMessage('Demonstration complete. Final part: irregular optimized.',False)

if __name__=='__main__':
    try: run('compare')
    except Exception as exc:
        rl.Robolink().ShowMessage(str(exc),True); raise
