"""Import in the painting station, then double-click to build DEMO_IRREGULAR.
Positions below are clipped to the provided Irregular_Plate.stl in millimetres.
"""
import sys
from robodk import robolink, robomath

MACRO = 'Paint_Irregular_Plate'
PROGRAM = 'DEMO_IRREGULAR'
HANDLE = 'MECE574.IrregularSpray'
TAG = 'MECE574.IrregularDemo'
VERSION = b'irregular-plate-v1'
# Horizontal sections of the STL top face after a 20 mm inward edge offset.
ROWS = (
    (-100, ((-56.31726, 50.60152),)),
    (-60, ((-80, -44.43185), (20.43185, 80))),
    (-20, ((-80, -58.61445), (34.61445, 80))),
    (20, ((-80, -21.62286), (-2.37714, 80))),
    (60, ((-76.64601, -33.12148), (36.22093, 80))),
    (100, ((44.34593, 71.37564),)),
)


def strokes():
    for row, (y, spans) in enumerate(ROWS):
        if row % 2:
            spans = [(b, a) for a, b in reversed(spans)]
        for a, b in spans:
            yield (a, y), (b, y)


def item(rdk, name, kind):
    result = rdk.Item(name, kind)
    if not result.Valid() or result.Name() != name:
        raise ValueError(f"Cannot find '{name}' in the painting station.")
    return result


def setup(rdk):
    frame = item(rdk, 'workpiece frame', robolink.ITEM_TYPE_FRAME)
    parts = {p.Name(): p for p in frame.Childs() if p.Type() == robolink.ITEM_TYPE_OBJECT}
    samples = [p for name, p in parts.items() if name.lower() in ('irregular_plate', 'irregular_plate.stl')]
    if len(samples) != 1:
        raise ValueError("Place the supplied Irregular_Plate object under 'workpiece frame'.")
    robot = item(rdk, 'UR10', robolink.ITEM_TYPE_ROBOT)
    tools = {t.Name(): t for t in robot.Childs() if t.Type() == robolink.ITEM_TYPE_TOOL}
    gun = tools.get('Paint gun') or tools.get('Paint_gun_body_only')
    if gun is None:
        raise ValueError("The body-only paint gun is missing from UR10.")
    return frame, parts, samples[0], robot, gun


def show_part(parts, sample):
    for name, obj in parts.items():
        if 'plate' in name.lower():
            obj.setVisible(obj == sample)


def spray(rdk, action):
    if action == -1:
        _, parts, sample, _, gun = setup(rdk)
        show_part(parts, sample)
        rdk.Spray_Clear()
        rdk.setParam(HANDLE, '-1')
        near = [0, 0, -200, 5, 0, -200, 0, 10, -200, 1, 0, 0, 1]
        far = [0, 0, 50, 60, 0, 50, 0, 120, 50, 0, 0, 1, 0.2]
        options = 'ELLYPSE PROJECT PARTICLE=SPHERE(4,8,1,1,0.5) STEP=8x8 RAND=2'
        handle = rdk.Spray_Add(gun, sample, options, robomath.Mat([near, far]).tr())
        if handle < 0:
            raise RuntimeError('Could not initialize the spray.')
        rdk.Spray_SetState(robolink.SPRAY_OFF, handle)
        rdk.setParam(HANDLE, str(handle))
    elif action in (0, 1):
        value = rdk.getParam(HANDLE)
        if value is None or int(value) < 0:
            raise ValueError('Start DEMO_IRREGULAR from its first instruction.')
        rdk.Spray_SetState(robolink.SPRAY_ON if action else robolink.SPRAY_OFF, int(value))
    else:
        raise ValueError('Unknown spray action.')


def check(program):
    _, _, _, ratio, message = program.Update(robolink.COLLISION_ON)
    if not ratio >= 1.0:
        raise ValueError(f"RoboDK stopped the path check for {PROGRAM}.\n{message}")


def build(rdk):
    frame, parts, sample, robot, gun = setup(rdk)
    item(rdk, MACRO, robolink.ITEM_TYPE_PROGRAM_PYTHON)
    reference = parts.get('Square_Plate_200x200x10') or parts.get('Plate_200x240x10')
    if reference is None:
        raise ValueError('The original reference plate is missing from the workpiece frame.')
    taught = {t.Name(): t for t in frame.Childs() if t.Type() == robolink.ITEM_TYPE_TARGET}
    required = ('pass1_start', 'pass1_approach', 'pass5_end', 'pass5_retreat')
    for name in required:
        if name not in taught:
            raise ValueError(f"Missing taught target '{name}'.")
    existing = rdk.Item(PROGRAM, robolink.ITEM_TYPE_PROGRAM)
    have_program = existing.Valid() and existing.Name() == PROGRAM
    if have_program and existing.getParam(TAG) != VERSION:
        raise ValueError(f"Another program already uses the name {PROGRAM}.")
    visibility = [(obj, obj.Visible()) for n, obj in parts.items() if 'plate' in n.lower()]
    created = []
    joints = robot.Joints()
    try:
        show_part(parts, sample)
        if have_program:
            check(existing)
            return
        contour_frame = rdk.AddFrame('Irregular paint frame', sample)
        created.append(contour_frame)
        contour_frame.setPose(robomath.eye(4))
        ref_inv = reference.Pose().inv()
        local = {n: ref_inv * taught[n].Pose() for n in required}
        template = local['pass1_start']

        def target(name, xy, seed='pass1_start', offset_from=None):
            pos = [xy[0], xy[1], template.Pos()[2]]
            if offset_from:
                start = local[offset_from].Pos()
                lift = local[seed].Pos()
                pos = [p + b - a for p, a, b in zip(pos, start, lift)]
            # Make an independent copy of the taught orientation.
            pose = robomath.eye(4) * template
            pose.setPos(pos)
            point = rdk.AddTarget('irr_' + name, contour_frame, robot)
            created.append(point)
            point.setAsCartesianTarget()
            point.setJoints(taught[seed].Joints())
            point.setPose(pose)
            return point

        segments = list(strokes())
        approach = target('approach', segments[0][0], 'pass1_approach', 'pass1_start')
        pairs = [(target(f'{i}_start', a), target(f'{i}_end', b))
                 for i, (a, b) in enumerate(segments, 1)]
        retreat = target('retreat', segments[-1][1], 'pass5_retreat', 'pass5_end')
        program = rdk.AddProgram(PROGRAM, robot)
        created.append(program)
        program.setRunType(robolink.PROGRAM_RUN_ON_SIMULATOR)
        program.setPoseFrame(contour_frame)
        program.setPoseTool(gun)
        call = robolink.INSTRUCTION_CALL_PROGRAM
        program.RunInstruction(f'{MACRO}(-1)', call)
        program.setRounding(-1)
        program.MoveJ(approach)
        program.setSpeed(200)
        for start, end in pairs:
            program.MoveL(start)
            program.RunInstruction(f'{MACRO}(1)', call)
            program.MoveL(end)
            program.RunInstruction(f'{MACRO}(0)', call)
        program.MoveL(retreat)
        check(program)
        program.setParam(TAG, VERSION)
    except Exception:
        for obj in reversed(created):
            if obj.Valid():
                obj.Delete()
        for obj, visible in visibility:
            obj.setVisible(visible)
        raise
    finally:
        robot.setJoints(joints)


if __name__ == '__main__':
    link = robolink.Robolink()
    try:
        if link.RunMode() != robolink.RUNMODE_SIMULATE:
            raise ValueError('Run this macro in RoboDK simulation mode.')
        if len(sys.argv) > 1:
            spray(link, int(sys.argv[1]))
        else:
            build(link)
            link.ShowMessage('Path check passed. Double-click DEMO_IRREGULAR to paint, then save the station.', True)
    except Exception as exc:
        link.ShowMessage(str(exc), True)
        raise
