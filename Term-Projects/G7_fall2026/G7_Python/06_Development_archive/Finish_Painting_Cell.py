"""Open this file in the existing MECE 574 RoboDK station and double-click it.

The installer saves a separate .rdk with three native simulation programs
and a small embedded spray macro.
"""

from math import ceil
from pathlib import Path
import re
from tempfile import TemporaryDirectory

from robodk import robodialogs, robolink, robomath


SPRAY_MACRO = "MECE574_Spray"
FINAL_NAME = "MECE574_Adaptive_Painting_Final.rdk"
FRAME = "workpiece frame"
SQUARE = "Square_Plate_200x200x10"
RECTANGLE = "Plate_200x240x10"
MARGIN = 20.0
SPEED = 200.0
OWNER_KEY = "MECE574.PaintDemo"
OWNER = b"painting-cell-v1"

# Native program, plate, maximum row spacing, target prefix, clearance pair.
CASES = (
    ("DEMO_FIXED", SQUARE, 40, "pass", ("pass1_approach", "pass5_retreat")),
    ("DEMO_ADAPTIVE", RECTANGLE, 40, "dyn_200x240_pass",
     ("paint_200x240_approach", "paint_200x240_retreat")),
    ("PAINT_DEMO", RECTANGLE, 50, "dyn_200x240_s50_pass",
     ("paint_200x240_s50_approach", "paint_200x240_s50_retreat")),
)


def named(rdk, name, kind):
    item = rdk.Item(name, kind)
    if not item.Valid() or item.Name() != name:
        raise ValueError(f"Open your saved UR10 painting station. It needs '{name}'.")
    return item


def children(parent, kind):
    return {item.Name(): item for item in parent.Childs() if item.Type() == kind}


def paint_gun(robot):
    tools = children(robot, robolink.ITEM_TYPE_TOOL)
    for name in ("Paint gun", "Paint_gun_body_only"):
        if name in tools:
            return tools[name]
    raise ValueError("The body-only Paint gun is missing from UR10.")


def plates_in(frame):
    return {name: item for name, item in children(frame, robolink.ITEM_TYPE_OBJECT).items()
            if "plate" in name.lower()}


def show_plate(plates, name):
    if name not in plates:
        raise ValueError(f"'{name}' is missing from '{FRAME}'.")
    for other, plate in plates.items():
        if bool(plate.Visible()) != (other == name):
            plate.setVisible(other == name)
    return plates[name]


# RoboDK embeds this Python item in the saved station, alongside the native programs.
SPRAY_SOURCE = '''"""Paint applicator for the MECE 574 simulator."""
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
'''


def install_spray(rdk, station, directory, created):
    helper = rdk.Item(SPRAY_MACRO, robolink.ITEM_TYPE_PROGRAM_PYTHON)
    if helper.Valid() and helper.Name() == SPRAY_MACRO:
        if helper.getParam(OWNER_KEY) != OWNER:
            raise ValueError(f"'{SPRAY_MACRO}' is already in use by another macro.")
        return
    source = Path(directory) / (SPRAY_MACRO + ".py")
    source.write_text(SPRAY_SOURCE, encoding="utf-8")
    helper = rdk.AddFile(str(source), station)
    if not helper.Valid():
        raise RuntimeError("RoboDK could not embed the spray macro.")
    created.append(helper)
    if helper.Type() != robolink.ITEM_TYPE_PROGRAM_PYTHON:
        raise RuntimeError("RoboDK did not import the spray macro as a Python program.")
    helper.setName(SPRAY_MACRO)
    helper.setParam(OWNER_KEY, OWNER)


def box(x0, x1, y0, y1, z0, z1):
    vertices = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    faces = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
             (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))
    return [vertices[i] for a, b, c, d in faces for i in (a, b, c, a, c, d)]


def install_fixture(rdk, frame, robot, gun, plates, created):
    objects = children(frame, robolink.ITEM_TYPE_OBJECT)
    # Respect any holding hardware already modeled in this station.
    if any(item.Visible() and re.search(r"\b(fixture|clamp|chuck|vise|vice|jig)\b",
                                        name.replace("_", " "), re.I)
           for name, item in objects.items()):
        return
    # Both centered parts are 200 mm wide and their bottom face is at Z = -10 mm.
    triangles = box(-112, 112, -82, 82, -22, -10)
    triangles += box(-110, -100, -54, 54, -10, -3)
    triangles += box(100, 110, -54, 54, -10, -3)
    fixture = rdk.AddShape(robomath.Mat([list(v) for v in triangles]).tr())
    if not fixture.Valid():
        raise RuntimeError("RoboDK could not create the workpiece fixture.")
    created.append(fixture)
    fixture.setName("Workpiece fixture")
    fixture.setParent(frame)
    fixture.setPose(plates[SQUARE].Pose())
    fixture.setColor([0.33, 0.38, 0.42, 1.0])
    # The base and jaws intentionally contact the two interchangeable workpieces.
    for name in (SQUARE, RECTANGLE):
        if not rdk.setCollisionActivePair(robolink.COLLISION_OFF, fixture, plates[name]):
            raise RuntimeError("RoboDK could not register the workpiece contact with the fixture.")
    if not rdk.setCollisionActivePair(robolink.COLLISION_ON, gun, fixture):
        raise RuntimeError("RoboDK could not check the gun against the fixture.")
    for link in range(7):  # UR10 base and the six moving links
        if not rdk.setCollisionActivePair(robolink.COLLISION_ON, robot, fixture, link, 0):
            raise RuntimeError(f"RoboDK could not check UR10 link {link} against the fixture.")


def rows(plate_name, spacing):
    dims = re.search(r"plate_(\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)x\d+(?:\.\d+)?$", plate_name, re.I)
    if not dims:
        raise ValueError(f"Expected plate dimensions in '{plate_name}'.")
    width, height = map(float, dims.groups())
    x = width / 2 - MARGIN
    span = height - 2 * MARGIN
    if min(x, span, spacing) <= 0:
        raise ValueError("The plate must extend beyond its edge margin and spacing must be positive.")
    intervals = ceil(span / spacing)
    for row in range(intervals + 1):
        y = -span / 2 + row * span / intervals
        start = -x if row % 2 == 0 else x
        yield start, -start, y


def new_target(rdk, frame, robot, name, pose, seed, targets, created):
    target = rdk.AddTarget(name, frame, robot)
    created.append(target)
    target.setAsCartesianTarget()
    target.setJoints(seed.Joints())
    target.setPose(pose)
    targets[name] = target
    return target


def case_targets(rdk, frame, robot, targets, case, created):
    _, plate, spacing, prefix, clearance_names = case
    template = targets["pass1_start"]
    passes = []
    for number, (start_x, end_x, y) in enumerate(rows(plate, spacing), 1):
        pair = []
        for label, x in (("start", start_x), ("end", end_x)):
            name = f"{prefix}{number}_{label}"
            if name not in targets and plate != SQUARE:
                pose = template.Pose()
                pose.setPos([x, y, pose.Pos()[2]])
                new_target(rdk, frame, robot, name, pose, template, targets, created)
            pair.append(targets[name])
        passes.append(pair)
    clearances = []
    for name, end, original, lift in (
        (clearance_names[0], passes[0][0], "pass1_start", "pass1_approach"),
        (clearance_names[1], passes[-1][1], "pass5_end", "pass5_retreat"),
    ):
        if name not in targets and plate != SQUARE:
            pose = end.Pose()
            pos = pose.Pos()
            base = targets[original].Pose().Pos()
            raised = targets[lift].Pose().Pos()
            pose.setPos([p + b - a for p, a, b in zip(pos, base, raised)])
            new_target(rdk, frame, robot, name, pose, targets[lift], targets, created)
        clearances.append(targets[name])
    return clearances[0], passes, clearances[1]


def build_demo(rdk, robot, frame, gun, targets, case, created):
    name, plate, _, _, _ = case
    existing = rdk.Item(name, robolink.ITEM_TYPE_PROGRAM)
    if existing.Valid() and existing.Name() == name:
        if existing.getParam(OWNER_KEY) != OWNER:
            raise ValueError(f"'{name}' already belongs to another program. Rename it and run again.")
        return existing
    approach, passes, retreat = case_targets(rdk, frame, robot, targets, case, created)
    prog = rdk.AddProgram(name, robot)
    created.append(prog)
    prog.setRunType(robolink.PROGRAM_RUN_ON_SIMULATOR)
    prog.setPoseFrame(frame)
    prog.setPoseTool(gun)
    call = robolink.INSTRUCTION_CALL_PROGRAM
    reset = -2 if plate == SQUARE else -1
    prog.RunInstruction(f"{SPRAY_MACRO}({reset})", call)
    prog.MoveJ(approach)
    prog.setSpeed(SPEED)
    for start, end in passes:
        prog.MoveL(start)
        prog.RunInstruction(f"{SPRAY_MACRO}(1)", call)
        prog.MoveL(end)
        prog.RunInstruction(f"{SPRAY_MACRO}(0)", call)
    prog.MoveL(retreat)
    prog.setParam(OWNER_KEY, OWNER)
    prog.ShowInstructions(False)
    return prog


def destination(rdk):
    directory = Path(str(rdk.getParam("PATH_OPENSTATION") or Path.home()))
    if directory.suffix.lower() == ".rdk":
        directory = directory.parent
    if not directory.is_dir():
        directory = Path.home()
    guess = directory / FINAL_NAME
    version = 2
    while guess.exists():
        guess = directory / f"{Path(FINAL_NAME).stem}_{version}.rdk"
        version += 1
    result = robodialogs.getSaveFileName(
        path_preference=str(directory), strfile=guess.name,
        strtitle="Save the finished RoboDK station as a new file",
        defaultextension=".rdk", filetypes=[("RoboDK station", "*.rdk")],
    )
    if not result:
        return None
    output = Path(result)
    if output.suffix.lower() != ".rdk":
        output = output.with_suffix(".rdk")
    if output.exists():
        raise ValueError("That file already exists. Run again and choose a new filename.")
    return output


def finish(rdk):
    station = rdk.ActiveStation()
    robot = named(rdk, "UR10", robolink.ITEM_TYPE_ROBOT)
    frame = named(rdk, FRAME, robolink.ITEM_TYPE_FRAME)
    gun = paint_gun(robot)
    plates = plates_in(frame)
    for name in (SQUARE, RECTANGLE):
        if name not in plates:
            raise ValueError(f"Open the station containing '{name}' under '{FRAME}'.")
    output = destination(rdk)
    if output is None:
        return
    visibility = [(plate, plate.Visible()) for plate in plates.values()]
    targets = children(frame, robolink.ITEM_TYPE_TARGET)
    starting_joints = robot.Joints()
    created = []
    saving = False
    try:
        with TemporaryDirectory() as directory:
            install_spray(rdk, station, directory, created)
            install_fixture(rdk, frame, robot, gun, plates, created)
            for case in CASES:
                show_plate(plates, case[1])
                robot.setJoints(starting_joints)
                prog = build_demo(rdk, robot, frame, gun, targets, case, created)
                _, _, _, ratio, details = prog.Update(robolink.COLLISION_ON)
                if not ratio >= 1.0:
                    raise ValueError(f"The path check for '{prog.Name()}' stopped.\n{details}")
            # PAINT_DEMO is checked last, so the rectangle is visible when the file opens.
            robot.setJoints(starting_joints)
            if output.exists():
                raise FileExistsError(f"'{output}' now exists. Use a new filename.")
            saving = True
            rdk.Save(str(output), station)
            if not output.is_file() or output.stat().st_size == 0:
                raise OSError(f"RoboDK did not finish saving '{output}'.")
    except Exception:
        for item in reversed(created):
            if item.Valid():
                item.Delete()
        for plate, visible in visibility:
            plate.setVisible(visible)
        robot.setJoints(starting_joints)
        if saving and output.is_file() and output.stat().st_size == 0:
            output.unlink()
        raise
    rdk.ShowMessage(f"Saved {output}\n\nDouble-click PAINT_DEMO to run the final cycle.\n"
                    "DEMO_FIXED and DEMO_ADAPTIVE show the other two cases.", True)


if __name__ == "__main__":
    link = robolink.Robolink()
    try:
        if link.RunMode() != robolink.RUNMODE_SIMULATE:
            raise ValueError("Run this macro in RoboDK simulation mode.")
        finish(link)
    except KeyError as error:
        link.ShowMessage(f"The taught target '{error.args[0]}' is missing under '{FRAME}'.", True)
        raise
    except Exception as error:
        link.ShowMessage(str(error), True)
        raise
