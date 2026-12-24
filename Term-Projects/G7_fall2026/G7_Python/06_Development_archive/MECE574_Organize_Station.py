"""MECE574 station organization, simulation only.
No deletion, renaming, program instruction edits, geometry movement or saving.
Run from the existing validated V4 station. Save as a NEW file afterward.
"""
from robodk import robolink as rl
import re

FOLDERS = ('01 - Demonstration and analysis', '02 - Fixed painting',
           '03 - Adaptive painting', '04 - Optimized painting',
           '05 - Internal spray controls', '06 - Development archive')
PARTS = ('01_Square_Plate_200x200x10', '02_Plate_200x240x10', '03_Irregular_Plate')
EXPECTED = {'MECE574_ADAPTIVE_'+p+'_'+s for p in PARTS for s in ('100','200')}
EXPECTED.update('MECE574_OPTIMIZED_'+p+'_200' for p in PARTS)
EXPECTED.add('MECE574_FIXED_'+PARTS[0]+'_200')
CONTROLS = {'MECE574_V4_Spray_ON', 'MECE574_V4_Spray_OFF'}
CONTROLS.update('MECE574_V4_Select_Part_'+str(n) for n in (100,101,102,1000,1001,1002))
TOOLS = {'MECE574_V4_Demo','MECE574_V4_Compare_All'}
ARCHIVE = {'MECE574_Spray','Paint_Irregular_Plate','MECE574_Fix_Repeated_Save',
           'MECE574_V4_Polish','MECE574_V4_Polish_Fixed'}


def exact(rdk, name, typ):
    matches = [i for i in rdk.ItemList(typ) if i.Name() == name]
    if len(matches) != 1:
        raise RuntimeError('Expected exactly one item named %s; found %d.' % (name,len(matches)))
    return matches[0]


def main(rdk):
    if rdk.RunMode() != rl.RUNMODE_SIMULATE:
        raise RuntimeError('Use simulation mode only.')
    robot = exact(rdk,'UR10',rl.ITEM_TYPE_ROBOT)
    frame = exact(rdk,'workpiece frame',rl.ITEM_TYPE_FRAME)
    exact(rdk,'pass1_approach',rl.ITEM_TYPE_TARGET)
    programs = rdk.ItemList(rl.ITEM_TYPE_PROGRAM)
    macros = rdk.ItemList(rl.ITEM_TYPE_PROGRAM_PYTHON)
    if robot.Busy() or any(p.Busy() for p in programs):
        raise RuntimeError('Stop all painting programs first.')
    for n in EXPECTED:
        exact(rdk,n,rl.ITEM_TYPE_PROGRAM)
    for n in CONTROLS | TOOLS:
        exact(rdk,n,rl.ITEM_TYPE_PROGRAM_PYTHON)
    # Record the existing instructions. Only inspect them; never change them.
    counts = {p.Name():p.InstructionCount() for p in programs if p.Name() in EXPECTED}
    # Confirm the live programs refer to the repaired V4 callbacks.
    for p in programs:
        if p.Name() not in EXPECTED:
            continue
        refs = set()
        for i in range(p.InstructionCount()):
            d = p.setParam(i)
            if isinstance(d,dict):
                refs.update(re.findall(r'MECE574_V4_(?:Spray_ON|Spray_OFF|Select_Part_\d+)',str(d.get('Code',''))+' '+str(d.get('Name',''))))
        if not {'MECE574_V4_Spray_ON','MECE574_V4_Spray_OFF'}.issubset(refs) or not any(x.startswith('MECE574_V4_Select_Part_') for x in refs) or not refs.issubset(CONTROLS):
            raise RuntimeError('Unexpected spray dependencies in '+p.Name()+'. No items were moved.')
    folder_type = getattr(rl,'ITEM_TYPE_FOLDER',17)
    folders = []
    moves = []
    rdk.Render(False)
    try:
        # Official RoboDK Command API, not a nonexistent AddFolder method.
        for label in FOLDERS:
            matches = [x for x in rdk.ItemList(folder_type) if x.Name()==label]
            if not matches:
                rdk.Command('AddFolder',label)
            folders.append(exact(rdk,label,folder_type))
        def move(item,idx):
            old = item.Parent()
            dest = folders[idx]
            if old != dest:
                moves.append((item,old))
                item.setParent(dest)
                if item.Parent() != dest:
                    raise RuntimeError('RoboDK did not move '+item.Name())
        for p in programs:
            n = p.Name()
            if n in EXPECTED:
                idx = 1 if '_FIXED_' in n else 2 if '_ADAPTIVE_' in n else 3
            else:
                idx = 5  # legacy programs are retained, never deleted
            move(p,idx)
        for p in macros:
            n = p.Name()
            if n in TOOLS:
                move(p,0)
            elif n in CONTROLS:
                move(p,4)
            elif (n in ARCHIVE or n.startswith('Finish_Painting_Cell') or
                  n.startswith('MECE574_Organize_Station') or
                  re.fullmatch(r'MECE574_(?:Spray_ON|Spray_OFF|Select_Part_\d+)',n)):
                move(p,5)
            # Unknown scripts stay in their existing location.
        for p in programs:
            if p.Name() in counts and p.InstructionCount()!=counts[p.Name()]:
                raise RuntimeError('Instruction count changed unexpectedly: '+p.Name())
        # Presentation only: do not hide physical objects or alter frame parenting.
        for p in programs:
            p.ShowInstructions(False)
            p.setVisible(False)  # Display path
        for t in rdk.ItemList(rl.ITEM_TYPE_TARGET):
            t.setVisible(False)
        for f in rdk.ItemList(rl.ITEM_TYPE_FRAME):
            f.setParam('Tree','Collapse')
        robot.setParam('Tree','Collapse')
        for f in folders:
            f.setParam('Tree','Collapse')
        folders[0].setParam('Tree','Expand')
        rdk.setSelection([])
    except Exception:
        # Restore parent links if organization is interrupted; empty folders may remain.
        for item,old in reversed(moves):
            try:
                item.setParent(old)
            except Exception:
                pass
        raise
    finally:
        rdk.Render(True)
    rdk.ShowMessage('Station organized. All 10 painting programs and 8 spray callbacks retained. No items deleted. Run MECE574_V4_Compare_All again, then save as a new station. If paths reappear after checking, run this organizer again.',True)


if __name__ == '__main__':
    rdk = rl.Robolink()
    try:
        main(rdk)
    except Exception as exc:
        rdk.ShowMessage('MECE574 organizer: '+str(exc),True)
        raise
