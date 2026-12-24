from math import ceil, dist
from robodk import robolink

RDK = robolink.Robolink()

# Dimensions in mm. The plate is centered in the workpiece frame.
plate_x = 200
plate_y = 240
edge_margin = 20
max_pass_spacing = 50
paint_z = 0

x_limit = plate_x / 2 - edge_margin
y_limit = plate_y / 2 - edge_margin
intervals = ceil(2 * y_limit / max_pass_spacing)
spacing = 2 * y_limit / intervals

results = []
for row in range(intervals + 1):
    y = -y_limit + row * spacing
    start_x = -x_limit if row % 2 == 0 else x_limit

    for end, x in [("start", start_x), ("end", -start_x)]:
        name = f"pass{row + 1}_{end}"
        expected = (x, y, paint_z)
        template = RDK.Item("pass1_start", robolink.ITEM_TYPE_TARGET)
        frame = template.Parent()
        dynamic_name = f"dyn_{plate_x}x{plate_y}_s{max_pass_spacing}_{name}"

        point = RDK.Item(dynamic_name, robolink.ITEM_TYPE_TARGET)
        if not point.Valid() or point.Name() != dynamic_name:
            point = RDK.AddTarget(dynamic_name, frame)

        pose = template.Pose()
        pose.setPos([x, y, paint_z])
        point.setAsCartesianTarget()
        point.setPose(pose)
        target = RDK.Item(name, robolink.ITEM_TYPE_TARGET)

        if not target.Valid() or target.Name() != name:
            results.append(f"{name}: target missing")
            continue

        taught = target.Pose().Pos()
        error = dist(expected, taught)
        results.append(
            f"{name}: ({x:.0f}, {y:.0f}, {paint_z}) mm"
            f" | difference {error:.2f} mm"
        )

report = "\n".join(results)
print(report)
RDK.ShowMessage(report, True)