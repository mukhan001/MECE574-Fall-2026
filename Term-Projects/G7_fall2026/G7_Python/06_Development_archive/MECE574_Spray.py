"""Paint applicator for the MECE 574 simulator."""
import sys
from robodk import robolink, robomath


def operate(rdk, action):
    key = "MECE574.ActiveSpray"
    if action in (-2, -1):
        part_name = "Square_Plate_200x200x10" if action == -2 else "Plate_200x240x10"
        frame = rdk.Item("workpiece frame", robolink.ITEM_TYPE_FRAME)
        plates = {p.Name(): p for p in frame.Childs()
                  if p.Type() == robolink.ITEM_TYPE_OBJECT and "plate" in p.Name().lower()}
        plate = plates[part_name]
        for name, part in plates.items():
            part.setVisible(name == part_name)
        robot = rdk.Item("UR10", robolink.ITEM_TYPE_ROBOT)
        tools = {t.Name(): t for t in robot.Childs() if t.Type() == robolink.ITEM_TYPE_TOOL}
        gun = tools.get("Paint gun") or tools["Paint_gun_body_only"]
        rdk.Spray_Clear()
        rdk.setParam(key, "-1")
        # Near and far ellipse sections in TCP coordinates, with the original width.
        near = [0, 0, -200, 5, 0, -200, 0, 10, -200, 1, 0, 0, 1]
        far = [0, 0, 50, 60, 0, 50, 0, 120, 50, 0, 0, 1, 0.2]
        options = "ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.5) STEP=8x8 RAND=2"
        handle = rdk.Spray_Add(gun, plate, options, robomath.Mat([near, far]).tr())
        if handle is None or handle < 0:
            raise RuntimeError("RoboDK could not create the paint spray.")
        rdk.Spray_SetState(robolink.SPRAY_OFF, handle)
        rdk.setParam(key, str(handle))
    elif action in (0, 1):
        handle = rdk.getParam(key)
        if handle is None or int(handle) < 0:
            raise ValueError("Start the demo from its first instruction to initialize the spray.")
        state = robolink.SPRAY_ON if action else robolink.SPRAY_OFF
        rdk.Spray_SetState(state, int(handle))
    else:
        raise ValueError("Unknown spray instruction.")


if __name__ == "__main__":
    link = robolink.Robolink()
    if link.RunMode() == robolink.RUNMODE_SIMULATE:
        if len(sys.argv) > 1:
            operate(link, int(sys.argv[1]))
        else:
            link.ShowMessage("Double-click PAINT_DEMO to run the painting cycle.", True)
