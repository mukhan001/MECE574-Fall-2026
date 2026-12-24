"""Repair spray calls in the already-built MECE574 cell. No geometry changes, no save dialog."""
from robodk import robolink as rl
from pathlib import Path
import re
import tempfile

CALLBACK = 'from robodk import robolink as rl, robomath as rm\nPREFIX = \'MECE574 | \'\ndef named(rdk,name,kind):\n    obj=rdk.Item(name,kind)\n    if not obj.Valid() or obj.Name()!=name: raise RuntimeError(\'Missing station item: \'+name)\n    return obj\n\n\ndef get_station(rdk,rl):\n    robot=named(rdk,\'UR10\',rl.ITEM_TYPE_ROBOT)\n    frame=named(rdk,\'workpiece frame\',rl.ITEM_TYPE_FRAME)\n    gun=next((t for t in robot.Childs() if t.Type()==rl.ITEM_TYPE_TOOL and t.Name()==\'Paint gun\'),None)\n    if gun is None: gun=named(rdk,\'Paint_gun_body_only\',rl.ITEM_TYPE_TOOL)\n    parts=[p for p in frame.Childs() if p.Type()==rl.ITEM_TYPE_OBJECT and \'plate\' in p.Name().lower() and not p.Name().startswith(PREFIX)]\n    if not parts: raise RuntimeError(\'Import a flat STL under workpiece frame and include "plate" in its name.\')\n    return robot,frame,gun,parts\n\n\ndef set_part(rdk,rl,robot,gun,parts,selected):\n    for part in parts:\n        active=part==selected\n        part.setVisible(active)\n        for link in range(1,7):\n            rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,robot,part,link,0)\n        rdk.setCollisionActivePair(rl.COLLISION_ON if active else rl.COLLISION_OFF,gun,part)\n        for other in parts:\n            if other!=part: rdk.setCollisionActivePair(rl.COLLISION_OFF,part,other)\n\n\ndef spray(rdk,rl,rm,action):\n    if action>=100:\n        robot,frame,gun,parts=get_station(rdk,rl)\n        part=named(rdk,str(rdk.getParam(\'MECE574.Part.\'+str(action))),rl.ITEM_TYPE_OBJECT)\n        set_part(rdk,rl,robot,gun,parts,part)\n        rdk.Spray_Clear()\n        try: rdk.setSimulationSpeed(1.0)\n        except AttributeError: pass\n        # Virtual paint TCP is on the surface; nozzle is 200 mm behind it.\n        # Circular cross section removes dependence on raster orientation.\n        rgb=[0.10,0.76,0.55] if action>=1000 else [0.06,0.55,0.90]\n        near=[0,0,-200,5,0,-200,0,5,-200,*rgb,1]\n        far=[0,0,50,55,0,50,0,55,50,*rgb,1]\n        opts=\'ELLYPSE PROJECT PARTICLE=SPHERE(3,8) STEP=5x5 RAND=0\'\n        h=rdk.Spray_Add(gun,part,opts,rm.Mat([near,far]).tr())\n        if h is None or h<0: raise RuntimeError(\'Unable to initialize paint spray.\')\n        rdk.Spray_SetState(rl.SPRAY_OFF,h); rdk.setParam(\'MECE574.NewSpray\',str(h))\n    elif action in (0,1):\n        h=rdk.getParam(\'MECE574.NewSpray\')\n        if h is None or int(h)<0: raise RuntimeError(\'Start the program from its first instruction.\')\n        rdk.Spray_SetState(rl.SPRAY_ON if action else rl.SPRAY_OFF,int(h))\n    else: raise ValueError(\'Unknown spray action.\')\n\n\nrdk=rl.Robolink()\nif rdk.RunMode()!=rl.RUNMODE_SIMULATE:\n    raise RuntimeError(\'Simulation only\')\nspray(rdk,rl,rm,ACTION)\n'

def macro_name(action):
    if action==0: return 'MECE574_Spray_OFF'
    if action==1: return 'MECE574_Spray_ON'
    return 'MECE574_Select_Part_'+str(action)

def main():
    rdk=rl.Robolink()
    if rdk.RunMode()!=rl.RUNMODE_SIMULATE: raise RuntimeError('Simulation only')
    programs=[p for p in rdk.ItemList(rl.ITEM_TYPE_PROGRAM) if p.Name().startswith(('MECE574_ADAPTIVE_', 'MECE574_OPTIMIZED_', 'MECE574_FIXED_'))]
    if not programs: raise RuntimeError('Open your completed painting cell first.')
    edits=[]
    actions=set()
    pattern=re.compile(r'Finish_Painting_Cell\s*\(\s*(\d+)\s*\)')
    for p in programs:
        if p.Busy(): raise RuntimeError('Stop all painting programs first.')
        for i in range(p.InstructionCount()):
            d=p.setParam(i)
            if not isinstance(d,dict) or d.get('Type')!=rl.INS_TYPE_CODE: continue
            code=str(d.get('Code','')); name=str(d.get('Name',''))
            match=pattern.search(code) or pattern.search(name)
            if match:
                a=int(match.group(1)); actions.add(a); edits.append((p,i,a))
            elif 'Finish_Painting_Cell' in code or 'Finish_Painting_Cell' in name:
                raise RuntimeError('Unrecognized builder instruction in '+p.Name()+': '+repr(d))
    if not edits:
        rdk.ShowMessage('No old builder calls found. If already repaired, run an optimized painting program.',True); return
    for a in actions:
        if a not in (0,1) and a<100: raise RuntimeError('Invalid spray action '+str(a))
        if a>=100 and not rdk.getParam('MECE574.Part.'+str(a)):
            raise RuntimeError('Missing part parameter '+str(a))
    # Keep callback sources on disk as well as importing them into the station.
    directory=Path.home()/'MECE574_Spray_Callbacks'; directory.mkdir(exist_ok=True)
    rdk.Render(False)
    try:
        for a in sorted(actions):
            name=macro_name(a)
            f=directory/(name+'.py'); f.write_text(CALLBACK.replace('ACTION)',str(a)+')'),encoding='utf-8')
            old=rdk.Item(name,rl.ITEM_TYPE_PROGRAM_PYTHON)
            if old.Valid() and old.Name()==name: old.Delete()
            item=rdk.AddFile(str(f))
            if not item.Valid(): raise RuntimeError('Could not import '+name)
            item.setName(name)
        for p,i,a in edits:
            name=macro_name(a)
            p.setParam(i,{'Code':name,'Name':'Call '+name,'Behavior':rl.INSTRUCTION_CALL_PROGRAM})
            updated=p.setParam(i)
            if not isinstance(updated,dict) or str(updated.get('Code','')).strip() not in (name,name+'()'):
                raise RuntimeError('Could not verify instruction '+str(i)+' in '+p.Name()+': '+repr(updated))
        # Do not delete builder or native motion programs. No station saving is done here.
        rdk.Spray_Clear()
        rdk.setSelection([])
    finally:
        rdk.Render(True)
    rdk.ShowMessage('Repair complete: '+str(len(edits))+' spray calls updated across '+str(len(programs))+' painting programs. Save the station once with Ctrl+S, then run your optimized irregular program.',True)

if __name__=='__main__':
    try: main()
    except Exception as e:
        rl.Robolink().ShowMessage('MECE574 repair: '+str(e),True)
        raise
