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


rdk=rl.Robolink()
if rdk.RunMode()!=rl.RUNMODE_SIMULATE:
    raise RuntimeError('Simulation only')
spray(rdk,rl,rm,1000)
