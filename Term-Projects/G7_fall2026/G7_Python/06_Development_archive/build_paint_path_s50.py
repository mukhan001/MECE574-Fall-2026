"""Build a RoboDK painting program from the targets made by dynamic_spacing_50."""

import re

from robodk import robolink


def station_item(rdk, name, kind):
    item = rdk.Item(name, kind)
    if not item.Valid() or item.Name() != name:
        raise ValueError(f"Could not find '{name}' in the station.")
    return item


def painting_passes(targets, size):
    # Read the numbered pairs in painting order, even if the tree was reordered.
    pattern = re.compile(rf"dyn_{re.escape(size)}_s50_pass([1-9][0-9]*)_(start|end)")
    rows = {}
    for name, target in targets.items():
        match = pattern.fullmatch(name)
        if match:
            number = int(match.group(1))
            rows.setdefault(number, {})[match.group(2)] = target

    if not rows:
        raise ValueError(f"Run dynamic_spacing_50 for the {size} plate first.")
    passes = []
    for number in range(1, max(rows) + 1):
        row = rows.get(number, {})
        if "start" not in row or "end" not in row:
            raise ValueError(f"Pass {number} needs both a start and an end target.")
        passes.append((row["start"], row["end"]))
    return passes


def clearance_pose(endpoint, taught_endpoint, taught_clearance):
    # Transfer the taught approach or retreat displacement in workpiece coordinates.
    pose = endpoint.Pose()
    position = pose.Pos()
    original = taught_endpoint.Pose().Pos()
    clearance = taught_clearance.Pose().Pos()
    pose.setPos([p + c - o for p, c, o in zip(position, clearance, original)])
    return pose


def build(rdk):
    robot = station_item(rdk, "UR10", robolink.ITEM_TYPE_ROBOT)
    frame = station_item(rdk, "workpiece frame", robolink.ITEM_TYPE_FRAME)
    items = frame.Childs()
    plates = [item for item in items if item.Type() == robolink.ITEM_TYPE_OBJECT
              and item.Visible() and "plate_" in item.Name().lower()]
    if not plates:
        raise ValueError("Show the plate you want to paint under 'workpiece frame'.")
    plate = plates[0] if len(plates) == 1 else rdk.ItemUserPick("Select the plate to paint", plates)
    if not plate.Valid():
        return "No plate selected."
    dimensions = re.search(r"plate_(\d+(?:\.\d+)?x\d+(?:\.\d+)?)x\d+(?:\.\d+)?$",
                           plate.Name(), re.IGNORECASE)
    if not dimensions:
        raise ValueError("Use a plate name such as Plate_200x240x10 to match its targets.")
    size = dimensions.group(1)
    name = f"paint_{size}_s50"
    existing = rdk.Item(name, robolink.ITEM_TYPE_PROGRAM)
    if existing.Valid() and existing.Name() == name:
        return f"'{name}' already exists. Select it in the tree to check its path."

    station_item(rdk, "SprayOn", robolink.ITEM_TYPE_PROGRAM_PYTHON)
    tools = {item.Name(): item for item in robot.Childs() if item.Type() == robolink.ITEM_TYPE_TOOL}
    gun = tools.get("Paint_gun_body_only") or tools.get("Paint gun")
    if gun is None:
        raise ValueError("Could not find the body-only 'Paint gun' under UR10.")
    targets = {item.Name(): item for item in items if item.Type() == robolink.ITEM_TYPE_TARGET}
    passes = painting_passes(targets, size)

    offsets = [
        ("approach", passes[0][0], "pass1_start", "pass1_approach"),
        ("retreat", passes[-1][1], "pass5_end", "pass5_retreat"),
    ]
    clearance_targets = []
    created = []
    try:
        for label, endpoint, original, clearance in offsets:
            if original not in targets or clearance not in targets:
                raise ValueError(f"Expected the taught targets '{original}' and '{clearance}'.")
            pose = clearance_pose(endpoint, targets[original], targets[clearance])
            target_name = f"{name}_{label}"
            if target_name in targets:
                raise ValueError(f"A target named '{target_name}' already exists. Check its program link.")
            target = rdk.AddTarget(target_name, frame, robot)
            created.append(target)
            target.setAsCartesianTarget()
            target.setJoints(targets[clearance].Joints())
            target.setPose(pose)
            clearance_targets.append(target)

        approach, retreat = clearance_targets
        program = rdk.AddProgram(name, robot)
        created.append(program)
        program.setPoseFrame(frame)
        program.setPoseTool(gun)
        call = robolink.INSTRUCTION_CALL_PROGRAM
        program.RunInstruction("SprayOn(-1)", call)
        program.MoveJ(approach)
        for start, end in passes:
            program.MoveL(start)
            program.RunInstruction("SprayOn(1)", call)
            program.MoveL(end)
            program.RunInstruction("SprayOn(0)", call)
        program.MoveL(retreat)
    except Exception:
        # Roll back only items created by this invocation.
        for item in reversed(created):
            if item.Valid():
                item.Delete()
        raise
    return f"Created '{name}' with {len(passes)} painting passes. Ready for the path check."


if __name__ == "__main__":
    rdk = robolink.Robolink()
    try:
        message = build(rdk)
    except ValueError as error:
        message = str(error)
    rdk.ShowMessage(message, True)
