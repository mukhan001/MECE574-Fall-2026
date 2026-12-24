"""Create two simulator programs for the MECE 574 rectangular-plate speed test."""

from robodk import robolink


PAINT_SPEEDS = (100, 200)  # mm/s during each of the five painting strokes
TRAVEL_SPEED = 200         # mm/s during all spray-off linear moves


def station_item(rdk, name, kind):
    item = rdk.Item(name, kind)
    if not item.Valid() or item.Name() != name:
        raise ValueError(f"Could not find '{name}' in the station.")
    return item


def spray(program, state):
    program.RunInstruction(f"SprayOn({state})", robolink.INSTRUCTION_CALL_PROGRAM)


def write_trial(program, frame, gun, approach, passes, retreat, paint_speed):
    # Only the program receives motion instructions. The builder never runs it.
    program.setRunType(robolink.PROGRAM_RUN_ON_SIMULATOR)
    program.setPoseFrame(frame)
    program.setPoseTool(gun)
    spray(program, -1)
    program.MoveJ(approach)
    program.setSpeed(TRAVEL_SPEED)
    for start, end in passes:
        program.MoveL(start)
        program.setSpeed(paint_speed)
        spray(program, 1)
        program.MoveL(end)
        spray(program, 0)
        program.setSpeed(TRAVEL_SPEED)
    program.MoveL(retreat)


def build(rdk):
    robot = station_item(rdk, "UR10", robolink.ITEM_TYPE_ROBOT)
    frame = station_item(rdk, "workpiece frame", robolink.ITEM_TYPE_FRAME)
    station_item(rdk, "SprayOn", robolink.ITEM_TYPE_PROGRAM_PYTHON)
    children = frame.Childs()
    visible_plates = [part.Name() for part in children
                      if part.Type() == robolink.ITEM_TYPE_OBJECT
                      and part.Visible() and "plate" in part.Name().lower()]
    if visible_plates != ["Plate_200x240x10"]:
        raise ValueError("Under 'workpiece frame', show Plate_200x240x10 and hide the other plate.")

    tools = {tool.Name(): tool for tool in robot.Childs() if tool.Type() == robolink.ITEM_TYPE_TOOL}
    gun = tools.get("Paint_gun_body_only") or tools.get("Paint gun")
    if gun is None:
        raise ValueError("Could not find the body-only Paint gun under UR10.")

    targets = {item.Name(): item for item in children if item.Type() == robolink.ITEM_TYPE_TARGET}
    try:
        approach = targets["paint_200x240_s50_approach"]
        retreat = targets["paint_200x240_s50_retreat"]
        passes = []
        for number in range(1, 6):
            prefix = f"dyn_200x240_s50_pass{number}"
            passes.append((targets[prefix + "_start"], targets[prefix + "_end"]))
    except KeyError as error:
        raise ValueError(f"Expected target '{error.args[0]}' under 'workpiece frame'.") from error

    messages = []
    created = []
    try:
        for speed in PAINT_SPEEDS:
            name = f"speed_{speed}_s50"
            existing = rdk.Item(name, robolink.ITEM_TYPE_PROGRAM)
            if existing.Valid() and existing.Name() == name:
                messages.append(f"{name} already exists.")
                continue
            program = rdk.AddProgram(name, robot)
            created.append(program)
            write_trial(program, frame, gun, approach, passes, retreat, speed)
            messages.append(f"Created {name}.")
    except Exception:
        for program in reversed(created):
            if program.Valid():
                program.Delete()
        raise
    return "\n".join(messages)


if __name__ == "__main__":
    rdk = robolink.Robolink()
    try:
        result = build(rdk)
    except ValueError as error:
        result = str(error)
    rdk.ShowMessage(result, True)
