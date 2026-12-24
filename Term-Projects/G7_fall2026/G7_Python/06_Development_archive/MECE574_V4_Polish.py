"""MECE574 V4 finish: simulation only. No station save, no robot path rebuild.
Open V3 or V4, import this script and run it once. Save manually after checking.
"""
from robodk import robolink as rl, robomath as rm
from pathlib import Path
import re

CALLBACK='from robodk import robolink as rl, robomath as rm\nPREFIX = \'MECE574 | \'\ndef named(rdk,name,kind):\n    obj=rdk.Item(name,kind)\n    if not obj.Valid() or obj.Name()!=name: raise RuntimeError(\'Missing station item: \'+name)\n    return obj\n\n\ndef get_station(rdk,rl):\n    robot=named(rdk,\'UR10\',rl.ITEM_TYPE_ROBOT)\n    frame=named(rdk,\'workpiece frame\',rl.ITEM_TYPE_FRAME)\n    gun=next((t for t in robot.Childs() if t.Type()==rl.ITEM_TYPE_TOOL and t.Name()==\'Paint gun\'),None)\n    if gun is None: gun=named(rdk,\'Paint_gun_body_only\',rl.ITEM_TYPE_TOOL)\n    parts=[p for p in frame.Childs() if p.Type()==rl.ITEM_TYPE_OBJECT and \'plate\' in p.Name().lower() and not p.Name().startswith(PREFIX)]\n    if not parts: raise RuntimeError(\'Import a flat STL under workpiece frame and include "plate" in its name.\')\n    return robot,frame,gun,parts\n\n\ndef set_part(rdk,rl,robot,gun,parts,selected):\n    for part in parts:\n        active=part==selected\n        part.setVisible(active)\n        for link in range(1,7):\n            rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,robot,part,link,0)\n        rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,gun,part)\n        for other in parts:\n            if other!=part: rdk.setCollisionActivePair(rl.COLLISION_OFF,part,other)\n\n\ndef spray(rdk,rl,rm,action):\n    if action>=100:\n        robot,frame,gun,parts=get_station(rdk,rl)\n        part=named(rdk,str(rdk.getParam(\'MECE574.Part.\'+str(action))),rl.ITEM_TYPE_OBJECT)\n        set_part(rdk,rl,robot,gun,parts,part)\n        rdk.Spray_Clear()\n        try: rdk.setSimulationSpeed(1.0)\n        except AttributeError: pass\n        # Virtual paint TCP is on the surface; nozzle is 200 mm behind it.\n        # Circular cross section removes dependence on raster orientation.\n        rgb=[0.10,0.76,0.55] if action>=1000 else [0.06,0.55,0.90]\n        near=[0,0,-200,5,0,-200,0,5,-200,*rgb,1]\n        far=[0,0,50,55,0,50,0,55,50,*rgb,1]\n        opts=\'ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.2) STEP=9x9 RAND=0\'\n        h=rdk.Spray_Add(gun,part,opts,rm.Mat([near,far]).tr())\n        if h is None or h<0: raise RuntimeError(\'Unable to initialize paint spray.\')\n        rdk.Spray_SetState(rl.SPRAY_OFF,h); rdk.setParam(\'MECE574.NewSpray\',str(h))\n    elif action in (0,1):\n        h=rdk.getParam(\'MECE574.NewSpray\')\n        if h is None or int(h)<0: raise RuntimeError(\'Start the program from its first instruction.\')\n        rdk.Spray_SetState(rl.SPRAY_ON if action else rl.SPRAY_OFF,int(h))\n    else: raise ValueError(\'Unknown spray action.\')\n\n\nrdk=rl.Robolink()\nif rdk.RunMode()!=rl.RUNMODE_SIMULATE:\n    raise RuntimeError(\'Simulation only\')\nspray(rdk,rl,rm,ACTION)\n'
HELPER='from robodk import robolink as rl, robomath as rm\nPREFIX = \'MECE574 | \'\ndef named(rdk,name,kind):\n    obj=rdk.Item(name,kind)\n    if not obj.Valid() or obj.Name()!=name: raise RuntimeError(\'Missing station item: \'+name)\n    return obj\n\n\ndef get_station(rdk,rl):\n    robot=named(rdk,\'UR10\',rl.ITEM_TYPE_ROBOT)\n    frame=named(rdk,\'workpiece frame\',rl.ITEM_TYPE_FRAME)\n    gun=next((t for t in robot.Childs() if t.Type()==rl.ITEM_TYPE_TOOL and t.Name()==\'Paint gun\'),None)\n    if gun is None: gun=named(rdk,\'Paint_gun_body_only\',rl.ITEM_TYPE_TOOL)\n    parts=[p for p in frame.Childs() if p.Type()==rl.ITEM_TYPE_OBJECT and \'plate\' in p.Name().lower() and not p.Name().startswith(PREFIX)]\n    if not parts: raise RuntimeError(\'Import a flat STL under workpiece frame and include "plate" in its name.\')\n    return robot,frame,gun,parts\n\n\ndef set_part(rdk,rl,robot,gun,parts,selected):\n    for part in parts:\n        active=part==selected\n        part.setVisible(active)\n        for link in range(1,7):\n            rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,robot,part,link,0)\n        rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,gun,part)\n        for other in parts:\n            if other!=part: rdk.setCollisionActivePair(rl.COLLISION_OFF,part,other)\n\n\ndef spray(rdk,rl,rm,action):\n    if action>=100:\n        robot,frame,gun,parts=get_station(rdk,rl)\n        part=named(rdk,str(rdk.getParam(\'MECE574.Part.\'+str(action))),rl.ITEM_TYPE_OBJECT)\n        set_part(rdk,rl,robot,gun,parts,part)\n        rdk.Spray_Clear()\n        try: rdk.setSimulationSpeed(1.0)\n        except AttributeError: pass\n        # Virtual paint TCP is on the surface; nozzle is 200 mm behind it.\n        # Circular cross section removes dependence on raster orientation.\n        rgb=[0.10,0.76,0.55] if action>=1000 else [0.06,0.55,0.90]\n        near=[0,0,-200,5,0,-200,0,5,-200,*rgb,1]\n        far=[0,0,50,55,0,50,0,55,50,*rgb,1]\n        opts=\'ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.2) STEP=9x9 RAND=0\'\n        h=rdk.Spray_Add(gun,part,opts,rm.Mat([near,far]).tr())\n        if h is None or h<0: raise RuntimeError(\'Unable to initialize paint spray.\')\n        rdk.Spray_SetState(rl.SPRAY_OFF,h); rdk.setParam(\'MECE574.NewSpray\',str(h))\n    elif action in (0,1):\n        h=rdk.getParam(\'MECE574.NewSpray\')\n        if h is None or int(h)<0: raise RuntimeError(\'Start the program from its first instruction.\')\n        rdk.Spray_SetState(rl.SPRAY_ON if action else rl.SPRAY_OFF,int(h))\n    else: raise ValueError(\'Unknown spray action.\')\n\n\n\nimport csv, re, time\nfrom pathlib import Path\n\ndef cases(rdk):\n    return sorted((p for p in rdk.ItemList(rl.ITEM_TYPE_PROGRAM) if p.Name().startswith((\'MECE574_FIXED_\', \'MECE574_ADAPTIVE_\', \'MECE574_OPTIMIZED_\'))), key=lambda p:p.Name())\n\ndef selected_code(p):\n    for i in range(p.InstructionCount()):\n        d=p.setParam(i)\n        if isinstance(d,dict):\n            m=re.search(r\'MECE574_(?:V4_)?Select_Part_(\\d+)\',str(d.get(\'Code\',\'\'))+\' \'+str(d.get(\'Name\',\'\')))\n            if m: return int(m.group(1))\n    raise RuntimeError(\'Part selection missing: \'+p.Name())\n\ndef verify(rdk,robot,gun,parts,p,home):\n    code=selected_code(p)\n    part=named(rdk,str(rdk.getParam(\'MECE574.Part.\'+str(code))),rl.ITEM_TYPE_OBJECT)\n    set_part(rdk,rl,robot,gun,parts,part)\n    robot.setJoints(home) # simulation-only independent test starting pose\n    n,t,d,ratio,msg=p.Update(rl.COLLISION_ON,3600,5.0,3.0)\n    ok=ratio>=0.999999 and n>0\n    return [p.Name(),part.Name(),code,n,t,d,ratio,\'PASS\' if ok else \'FAIL\',msg]\n\ndef choose(programs,mode,part):\n    for p in programs:\n        s=p.Name().lower()\n        if (\'_\'+mode.lower()+\'_\') in s and part in s and s.endswith(\'_200\'): return p\n    raise RuntimeError(\'Missing \'+mode+\' \'+part+\' 200 mm/s case\')\n\ndef run(mode):\n    rdk=rl.Robolink()\n    if rdk.RunMode()!=rl.RUNMODE_SIMULATE: raise RuntimeError(\'Simulation only\')\n    robot,frame,gun,parts=get_station(rdk,rl)\n    programs=cases(rdk)\n    if not programs or robot.Busy() or any(p.Busy() for p in programs): raise RuntimeError(\'Stop all robot programs first.\')\n    home=named(rdk,\'pass1_approach\',rl.ITEM_TYPE_TARGET).Joints()\n    original=robot.Joints()\n    rdk.setCollisionActive(rl.COLLISION_ON)\n    if mode==\'compare\':\n        rows=[]; rdk.Spray_Clear(); rdk.Render(False)\n        try:\n            for p in programs:\n                try: rows.append(verify(rdk,robot,gun,parts,p,home))\n                except Exception as exc: rows.append([p.Name(),\'\',\'\',\'\',\'\',\'\',\'\',\'ERROR\',str(exc)])\n        finally:\n            robot.setJoints(original)\n            target=next((x for x in parts if \'irregular\' in x.Name().lower()),parts[0])\n            set_part(rdk,rl,robot,gun,parts,target); rdk.Render(True)\n        folder=Path.home()/\'MECE574_Results\'; folder.mkdir(exist_ok=True)\n        path=folder/\'V4_RoboDK_Comparison.csv\'\n        with path.open(\'w\',newline=\'\',encoding=\'utf-8-sig\') as f:\n            w=csv.writer(f); w.writerow([\'Program\',\'Part\',\'Paint profile code\',\'Valid instructions\',\'RoboDK estimated cycle time (s)\',\'RoboDK path length (mm)\',\'Valid ratio\',\'Collision/kinematics result\',\'Message\']); w.writerows(rows)\n        rdk.ShowMessage(str(sum(r[7]==\'PASS\' for r in rows))+\'/\'+str(len(rows))+\' programs passed. Results: \'+str(path),True)\n    else:\n        # Same square geometry for fair fixed/adaptive/optimized comparison,\n        # then different geometries to demonstrate adaptation. Reset between independent trials.\n        sequence=[choose(programs,\'fixed\',\'square\'),choose(programs,\'adaptive\',\'square\'),choose(programs,\'optimized\',\'square\'),choose(programs,\'optimized\',\'plate_200x240\'),choose(programs,\'optimized\',\'irregular\')]\n        for p in sequence:\n            result=verify(rdk,robot,gun,parts,p,home)\n            if result[7]!=\'PASS\': raise RuntimeError(\'Demo stopped: \'+p.Name()+\' failed path check. \'+str(result[-1]))\n        try:\n            for p in sequence:\n                rdk.Spray_Clear(); robot.setJoints(home)\n                rdk.ShowMessage(\'Demonstration: \'+p.Name(),False)\n                if p.RunCode()<=0: raise RuntimeError(\'Program did not start: \'+p.Name())\n                p.WaitFinished()\n                time.sleep(1.5)\n        finally: rdk.Spray_SetState(rl.SPRAY_OFF)\n        rdk.ShowMessage(\'Demonstration complete. Final part: irregular optimized.\',False)\n\nif __name__==\'__main__\':\n    try: run(MODE)\n    except Exception as exc:\n        rl.Robolink().ShowMessage(str(exc),True); raise\n'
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




def box(x0,x1,y0,y1,z0,z1):
    v=[(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    return [v[i] for a,b,c,d in ((0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)) for i in (a,b,c,a,c,d)]

def install_macro(rdk,folder,name,source):
    compile(source,name+'.py','exec')
    file=folder/(name+'.py'); file.write_text(source,encoding='utf-8')
    old=rdk.Item(name,rl.ITEM_TYPE_PROGRAM_PYTHON)
    if old.Valid() and old.Name()==name: old.Delete()
    obj=rdk.AddFile(str(file))
    if not obj.Valid(): raise RuntimeError('Could not import '+name)
    obj.setName(name)
    return obj

def main():
    rdk=rl.Robolink()
    if rdk.RunMode()!=rl.RUNMODE_SIMULATE: raise RuntimeError('Simulation only')
    robot,frame,gun,parts=get_station(rdk,rl)
    progs=[p for p in rdk.ItemList(rl.ITEM_TYPE_PROGRAM) if p.Name().startswith(('MECE574_FIXED_', 'MECE574_ADAPTIVE_', 'MECE574_OPTIMIZED_'))]
    if not progs or robot.Busy() or any(p.Busy() for p in progs): raise RuntimeError('Open the working V3/V4 station and stop all programs.')
    if not rdk.Item('MECE574_Spray_ON',rl.ITEM_TYPE_PROGRAM_PYTHON).Valid() and not rdk.Item('MECE574_V4_Spray_ON',rl.ITEM_TYPE_PROGRAM_PYTHON).Valid(): raise RuntimeError('The repaired V3 station is required.')
    folder=Path.home()/'MECE574_V4_Macros'; folder.mkdir(exist_ok=True)
    edits=[]; actions=set()
    pat=re.compile(r'MECE574_(?:V4_)?(Spray_ON|Spray_OFF|Select_Part_(\d+))')
    for p in progs:
        for i in range(p.InstructionCount()):
            d=p.setParam(i)
            if not isinstance(d,dict) or d.get('Type')!=rl.INS_TYPE_CODE: continue
            code=str(d.get('Code','')); name=str(d.get('Name',''))
            if 'Finish_Painting_Cell' in code or 'Finish_Painting_Cell' in name: raise RuntimeError('An unrepaired builder call remains in '+p.Name())
            m=pat.search(code) or pat.search(name)
            if m:
                a=1 if m[1]=='Spray_ON' else 0 if m[1]=='Spray_OFF' else int(m[2])
                edits.append((p,i,m[1])); actions.add((a,m[1]))
    if not edits: raise RuntimeError('No spray instructions were found.')
    for a,suffix in actions:
        if a>=100: named(rdk,str(rdk.getParam('MECE574.Part.'+str(a))),rl.ITEM_TYPE_OBJECT)
    new_objects=[]
    def add(name,color,boxes):
        name='MECE574 | V4 '+name
        previous=rdk.Item(name,rl.ITEM_TYPE_OBJECT)
        if previous.Valid() and previous.Name()==name: previous.Delete()
        points=[list(p) for b in boxes for p in box(*b)]
        obj=rdk.AddShape(rm.Mat(points).tr()); obj.setName(name); obj.setParent(frame); obj.setPose(rm.eye(4)); obj.setColor(color)
        new_objects.append(obj)
        for link in range(1,7): rdk.setCollisionActivePair(rl.COLLISION_ON,robot,obj,link,0)
        rdk.setCollisionActivePair(rl.COLLISION_ON,gun,obj)
        for other in rdk.ItemList(rl.ITEM_TYPE_OBJECT):
            if other!=obj: rdk.setCollisionActivePair(rl.COLLISION_OFF,obj,other) # static scene meshes only
        return obj
    rdk.Render(False)
    try:
        for a,suffix in sorted(actions):
            install_macro(rdk,folder,'MECE574_V4_'+suffix,CALLBACK.replace('ACTION)',str(a)+')'))
        for p,i,suffix in edits:
            name='MECE574_V4_'+suffix
            p.setParam(i,{'Code':name,'Name':'Call '+name,'Behavior':rl.INSTRUCTION_CALL_PROGRAM})
            d=p.setParam(i)
            if not isinstance(d,dict) or str(d.get('Code','')).strip() not in (name,name+'()'): raise RuntimeError('Could not verify edited call in '+p.Name())
        install_macro(rdk,folder,'MECE574_V4_Compare_All',HELPER.replace('run(MODE)',"run('compare')"))
        install_macro(rdk,folder,'MECE574_V4_Demo',HELPER.replace('run(MODE)',"run('demo')"))
        # Add fine mesh infill within the existing guard envelope, not in the working area.
        steel=[.22,.28,.32,1]; gray=[.48,.56,.62,1]; dark=[.09,.13,.16,1]; yellow=[.98,.72,.08,1]
        mesh=[]
        for y in (-870,870):
            mesh += [(x-3,x+3,y-3,y+3,183,700) for x in range(-1350,735,100)]
            mesh += [(-1380,740,y-3,y+3,z-3,z+3) for z in range(225,700,90)]
        mesh += [(-1403,-1397,y-3,y+3,183,700) for y in range(-825,850,100)]
        mesh += [(-1403,-1397,-850,850,z-3,z+3) for z in range(225,700,90)]
        add('12 Guard mesh infill',steel,mesh)
        # Stylized dry-filter extraction unit on rear wall, beyond original guard line.
        add('13 Rear extraction housing',gray,[(-1490,-1418,-410,410,-190,710)])
        add('14 Extraction filter face',dark,[(-1418,-1413,-375,375,-115,645)])
        add('15 Extraction louvers',gray,[(-1413,-1409,-360,360,z,z+10) for z in range(-90,630,45)])
        add('16 Entry safety stripes',yellow,[(780,815,y,y+50,-199,-197) for y in range(-810,800,100)])
        # Do not change any target, program movement or existing collision pairs.
        for p in rdk.ItemList(rl.ITEM_TYPE_PROGRAM):
            p.ShowInstructions(False); p.setVisible(False)
        for t in rdk.ItemList(rl.ITEM_TYPE_TARGET): t.setVisible(False)
        rdk.Spray_Clear(); rdk.setSelection([]); rdk.setCollisionActive(rl.COLLISION_ON)
    except Exception:
        for obj in new_objects:
            if obj.Valid(): obj.Delete()
        raise
    finally: rdk.Render(True)
    rdk.FitAll()
    rdk.ShowMessage('V4 polish installed. Robot targets unchanged. Run MECE574_V4_Compare_All first. Review failed cases before running MECE574_V4_Demo. Save manually with Ctrl+Shift+S.',True)

if __name__=='__main__':
    try: main()
    except Exception as exc:
        rl.Robolink().ShowMessage('MECE574 V4: '+str(exc),True); raise
