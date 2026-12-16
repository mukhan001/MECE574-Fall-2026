import json, os
from robodk import robolink
OUT = r"C:\Users\beyza\DOSYALARIM\Dersler\MECE.GRAD\MECE574\DualRobotLaserMarking\logs\probe2.json"
RDK = robolink.Robolink()
rep = {}
lib = RDK.getParam("PATH_LIBRARY")
files = []
for root, _, fs in os.walk(lib):
    for f in fs:
        if f.lower().endswith((".robot", ".tool")):
            files.append(os.path.relpath(os.path.join(root, f), lib))
rep["robot_tool_files"] = files
c = RDK.Item("Cube1", robolink.ITEM_TYPE_OBJECT)
rep["Cube1_Color"] = c.Color()
orig = c.Color()
c.setColor([0.85, 0.1, 0.1, 1.0]); rep["after_set_red"] = c.Color()
c.setColor(orig); rep["restored"] = c.Color()
rep["Table_Color"] = RDK.Item("Table", robolink.ITEM_TYPE_OBJECT).Color()
import robodk; rep["robodk_file"] = robodk.__file__
rep["has"] = {m: hasattr(robolink.Item, m) for m in ("Color","setColor","AddCurve","setParentStatic","MoveL_Test","MoveJ_Test","Update","AddShape")}
rep["has_rdk"] = {m: hasattr(robolink.Robolink, m) for m in ("AddStation","setCollisionActivePair","AddCurve","AddShape","Copy","Paste")}
os.makedirs(os.path.dirname(OUT), exist_ok=True)
json.dump(rep, open(OUT, "w"), indent=1)
