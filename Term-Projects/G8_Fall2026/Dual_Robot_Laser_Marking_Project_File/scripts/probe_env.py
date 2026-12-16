# Environment probe for the Dual Robot Laser Marking project.
# Writes a JSON report so the results can be read outside RoboDK.
import json, os, sys, traceback
OUT = r"C:\Users\beyza\DOSYALARIM\Dersler\MECE.GRAD\MECE574\DualRobotLaserMarking\logs\probe_env.json"
os.makedirs(os.path.dirname(OUT), exist_ok=True)
rep = {"python": sys.version, "executable": sys.executable}
try:
    import robodk
    from robodk import robolink
    rep["robodk_pkg"] = getattr(robodk, "__version__", "?")
    RDK = robolink.Robolink()
    rep["rdk_version"] = RDK.Version()
    lib = RDK.getParam("PATH_LIBRARY")
    rep["path_library"] = lib
    rep["path_station"] = RDK.getParam("PATH_OPENSTATION")
    found = []
    if lib and os.path.isdir(lib):
        for root, _, files in os.walk(lib):
            for f in files:
                fl = f.lower()
                if fl.endswith((".robot", ".tool")) and (fl.startswith(("ur", "universal")) or "laser" in fl or "gripper" in fl):
                    found.append(os.path.join(root, f))
            if len(found) > 200:
                break
    rep["library_hits"] = found[:200]
    # getColor / setColor check on existing objects
    colors = {}
    for name in ("Cube1", "Table"):
        it = RDK.Item(name, robolink.ITEM_TYPE_OBJECT)
        if it.Valid():
            colors[name] = it.getColor()
    rep["getColor_before"] = colors
    c1 = RDK.Item("Cube1", robolink.ITEM_TYPE_OBJECT)
    if c1.Valid():
        orig = c1.getColor()
        c1.setColor([0.9, 0.1, 0.1, 1.0])
        rep["getColor_after_set_red"] = c1.getColor()
        c1.setColor(orig)
        rep["getColor_restored"] = c1.getColor()
    rep["has_methods"] = {m: hasattr(robolink.Item, m) for m in ("getColor", "setColor", "AddGeometry", "setParentStatic", "AttachClosest", "DetachAll", "MoveL_Test", "MoveJ_Test", "Collisions", "setCollisionActivePair")}
    rep["ok"] = True
except Exception:
    rep["ok"] = False
    rep["error"] = traceback.format_exc()
with open(OUT, "w") as f:
    json.dump(rep, f, indent=2, default=str)
print(json.dumps(rep, default=str)[:2000])
