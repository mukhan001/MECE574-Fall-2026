from robodk import robolink
from robodk.robomath import Mat
RDK = robolink.Robolink()
for n in ("Plate_01", "Plate_02"):
    p = RDK.Item(n, robolink.ITEM_TYPE_OBJECT)
    for cid in range(3):
        try:
            pts, name = p.GetPoints(robolink.FEATURE_CURVE, cid)
            print(n, cid, name, len(pts), pts[:2])
        except Exception as e:
            print(n, cid, "ERR", e)
    print(n, "color", p.Color())
