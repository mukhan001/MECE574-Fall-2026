"""G9 corrected native spray replay. Run in simulation, with the final station open."""
from pathlib import Path
import argparse, json, math
from robodk.robolink import *
from robodk.robomath import Mat

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--strategy", choices=["indexed","synchronized","both"], default="both")
    parser.add_argument("--speed",type=float,default=5,help="5 reproduces validation setting; higher speeds may reduce visible particle density.")
    args=parser.parse_args()
    if args.speed<=0: raise ValueError("Speed must be positive")
    folder = Path(__file__).resolve().parent
    RDK=Robolink()
    RDK.setRunMode(RUNMODE_SIMULATE)
    robot=RDK.Item("UR10",ITEM_TYPE_ROBOT)
    tool=RDK.Item("G9_Spray_Gun",ITEM_TYPE_TOOL)
    part=RDK.Item("Mirror_Housing",ITEM_TYPE_OBJECT)
    frame=RDK.Item("Workpiece_Frame",ITEM_TYPE_FRAME)
    if not all(x.Valid() for x in (robot,tool,part,frame)):
        raise RuntimeError("Open G9_3D_Spray_Painting_FINAL_SUBMISSION.rdk first.")
    if part.Parent().Name()!=frame.Name() or abs(frame.Pose().Pos()[2]-101.2)>0.1:
        raise RuntimeError("Incorrect station geometry; open the elevated final station.")
    RDK.setCollisionActive(COLLISION_ON)
    robot.setPoseTool(tool)
    def pairs():
        return {tuple(sorted(((a.Name(),int(i)),(b.Name(),int(j))))) for a,b,i,j in RDK.CollisionActivePairList()}
    initial=pairs()
    if len(initial)!=65 or RDK.Collisions()!=0: raise RuntimeError("Expected 65 active collision pairs and zero collisions.")
    home=[0,-90,-90,0,90,0,0]
    pose=robot.Joints().list()
    if len(pose)!=7 or max(abs(a-b) for a,b in zip(home,pose))>0.1:
        raise RuntimeError("Start from the verified home position; reopen the saved final station.")
    limit_low,limit_high,_=robot.JointLimits()
    low,high=limit_low.list(),limit_high.list()
    previous_speed=RDK.SimulationSpeed()
    spray=None
    def move(target):
        if len(target)!=7 or any(not math.isfinite(x) or x<l-1e-6 or x>h+1e-6 for x,l,h in zip(target,low,high)):
            raise RuntimeError("Joint limit or invalid target")
        robot.MoveJ(target)
        RDK.Update()
        if RDK.Collisions(): raise RuntimeError("Collision detected; spray stopped.")
    try:
        RDK.Render(True)
        RDK.setSimulationSpeed(args.speed)
        for strategy in (["indexed","synchronized"] if args.strategy=="both" else [args.strategy]):
            data=json.loads((folder/f"G9_Elevated_V7_{strategy}_Cycle.json").read_text())
            assert data["strategy"]==strategy and len(data["commands"])==32
            assert all(len(c["painting"])==19 and c["transfer"][-1]==c["painting"][0] for c in data["commands"])
            assert data["return"][-1]==home
            RDK.Spray_SetState(SPRAY_OFF)
            RDK.Spray_Clear()
            color=[1.,0.8,0.,1.]
            near=[0,0,0,1,0,0,0,1,0]+color
            far=[0,0,210,35,0,210,0,35,210]+color
            spray=RDK.Spray_Add(tool,part,"ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.5) STEP=8x8 RAND=0",Mat([near,far]).tr())
            if spray<0: raise RuntimeError("Failed to create native spray.")
            previous_hits=0.; missed=[]
            for cmd in data["commands"]:
                RDK.Spray_SetState(SPRAY_OFF,spray)
                for q in cmd["transfer"]: move(q)
                RDK.Spray_SetState(SPRAY_ON,spray)
                for q in cmd["painting"][1:]: move(q)
                RDK.Spray_SetState(SPRAY_OFF,spray)
                _,stats=RDK.Spray_GetStats(spray)
                count=float(stats[3,0]); percent=float(stats[1,0]); hits=count*percent/100
                if hits<=previous_hits+0.01: missed.append(cmd["pass_id"])
                previous_hits=hits
                print(f"{strategy} | Pass {cmd['pass_id']:02d}/32 | cumulative target hits {percent:.2f}% | particles {count:.0f}",flush=True)
            for q in data["return"]: move(q)
            assert pairs()==initial and RDK.Collisions()==0
            assert max(abs(a-b) for a,b in zip(robot.Joints().list(),home))<0.1
            print(f"{strategy}: {'PASS' if count>0 and not missed else 'REVIEW SPRAY'} | {percent:.2f}% particle hits | missed passes {missed}")
    finally:
        RDK.Spray_SetState(SPRAY_OFF)
        RDK.setSimulationSpeed(previous_speed)
        RDK.Render(True)
        RDK.Update()
        print("Collision pairs:",len(pairs()),"| Current collisions:",RDK.Collisions())
if __name__=="__main__": main()
