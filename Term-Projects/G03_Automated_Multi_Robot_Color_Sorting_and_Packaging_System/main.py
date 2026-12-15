import argparse
import math
import os
import random
import sys
import time

from robodk.robolink import *
from robodk.robomath import *

COLORS = ['yellow', 'red', 'green']

R1 = dict(robot='Robot_1_Sorting', base='Base_R1_Sorting', tool='r1 vacuum',
          approach='R1_Input_Approach', pick='R1_Input_Pick')

LINES = {
    'yellow': dict(frame='CY_Yellow', r1_approach='R1_Yellow_Approach', r1_drop='R1_Yellow_Drop',
                   robot='Robot_2_Yellow', base='Base_R2_Yellow', tool='r2 vacuum', prefix='R2_Yellow',
                   carton='Carton_Yellow', carton_frame='Carton_Yellow_Frame', rgb=[1.0, 0.82, 0.05, 1.0]),
    'red': dict(frame='CR_Red', r1_approach='R1_Red_Approach', r1_drop='R1_Red_Drop',
                robot='Robot_3_Red', base='Base_R3_Red', tool='r3 vacuum', prefix='R3_Red',
                carton='Carton_Red', carton_frame='Carton_Red_Frame', rgb=[0.85, 0.1, 0.08, 1.0]),
    'green': dict(frame='CG_Green', r1_approach='R1_Green_Approach', r1_drop='R1_Green_drop',
                  robot='Robot_4_Green', base='Base_R4_Green', tool='r4 vacuum', prefix='R4_Green',
                  carton='Carton_Green', carton_frame='Carton_Green_Frame', rgb=[0.1, 0.68, 0.18, 1.0]),
}

INPUT_BELT_TOP = 48.0
OUTPUT_BELT_TOP = -2.0
REST_GAP = 0.5
INPUT_ENTRY_X = -2780.0
INPUT_SPACING = 150.0
LINE_CLEARANCE = 100.0
CARTON_FLOOR = 4.0
SLOTS = [(-37.0, 37.0), (37.0, 37.0), (-37.0, -37.0), (37.0, -37.0)]
ZONES = {'yellow': ['Z23'], 'red': ['Z23', 'Z34'], 'green': ['Z34']}
CARTON_SWAP_S = 6.0
FULL_CARTON_STEP = 350.0

SPEEDS = {
    'normal': dict(lin=300.0, joint=90.0, lin_acc=1000.0, joint_acc=300.0, conveyor=200.0),
    'fast': dict(lin=600.0, joint=180.0, lin_acc=2000.0, joint_acc=600.0, conveyor=350.0),
}


def packer_targets(color):
    p = LINES[color]['prefix']
    return dict(approach=p + '_Pick_Approach', pick=p + '_Pick',
                retract_pick=p + '_Retract_Pick', retract_carton=p + '_Retract_Carton',
                slot_approach=[p + '_Slot%d_Approach' % (i + 1) for i in range(4)],
                slot_drop=[p + '_Slot%d_Drop' % (i + 1) for i in range(4)])


def settled(pose, z):
    return transl(pose[0, 3], pose[1, 3], z) * rotz(math.atan2(pose[1, 0], pose[0, 0]))


class Box:
    def __init__(self, color, item):
        self.color = color
        self.item = item
        self.name = item.Name()
        self.x = 0.0


class Conveyor:
    def __init__(self, frame, stop_x, y=None):
        self.frame = frame
        self.stop_x = stop_x
        self.y = y
        self.boxes = []
        self.locks = set()

    def lead_at_stop(self):
        return bool(self.boxes) and self.boxes[0].x >= self.stop_x - 1e-6

    def step(self, dist):
        if not self.boxes or self.locks or dist <= 0 or self.lead_at_stop():
            return []
        d = min(dist, self.stop_x - self.boxes[0].x)
        for b in self.boxes:
            b.x += d
        return self.boxes


class Robot:
    def __init__(self, robot, frame, tool):
        self.robot = robot
        self.frame = frame
        self.tool = tool
        self.steps = []

    def idle(self):
        return not self.steps and not self.robot.Busy()

    def tick(self):
        while self.steps and not self.robot.Busy():
            kind, arg = self.steps.pop(0)
            if kind == 'movej':
                self.robot.MoveJ(arg, blocking=False)
                return
            if kind == 'movel':
                self.robot.MoveL(arg, blocking=False)
                return
            arg()


class Cell:
    def __init__(self, rdk, args):
        self.RDK = rdk
        self.args = args
        self.sp = SPEEDS[args.speed]
        self.blocked_until = {}
        self.zones_held = set()
        self.r1_waiting = False
        self.station = rdk.ActiveStation()
        self.template = self.get('Box_Template', ITEM_TYPE_OBJECT)
        self.c0_frame = self.get('C0_Input', ITEM_TYPE_FRAME)
        self.r1 = Robot(self.get(R1['robot'], ITEM_TYPE_ROBOT), self.get(R1['base'], ITEM_TYPE_FRAME),
                        self.get(R1['tool'], ITEM_TYPE_TOOL))
        self.t = {n: self.get(n, ITEM_TYPE_TARGET) for n in (R1['approach'], R1['pick'])}
        self.packers = {}
        self.cartons = {}
        for c in COLORS:
            L = LINES[c]
            self.packers[c] = Robot(self.get(L['robot'], ITEM_TYPE_ROBOT), self.get(L['base'], ITEM_TYPE_FRAME),
                                    self.get(L['tool'], ITEM_TYPE_TOOL))
            pt = packer_targets(c)
            names = [L['r1_approach'], L['r1_drop'], pt['approach'], pt['pick'], pt['retract_pick'],
                     pt['retract_carton']] + pt['slot_approach'] + pt['slot_drop']
            for n in names:
                self.t[n] = self.get(n, ITEM_TYPE_TARGET)
            self.cartons[c] = dict(frame=self.get(L['carton_frame'], ITEM_TYPE_FRAME),
                                   obj=self.get(L['carton'], ITEM_TYPE_OBJECT),
                                   count=0, number=1, full_since=None, boxes=[])

    def get(self, name, typ):
        it = self.RDK.Item(name, typ)
        if not it.Valid():
            raise Exception('Missing in station: ' + name)
        return it

    def now(self):
        return self.RDK.SimulationTime()

    def log(self, msg):
        print('[%6.1f] %s' % (self.now() - self.t0, msg))

    def reset(self):
        RDK = self.RDK
        RDK.Render(False)
        for it in RDK.ItemList(ITEM_TYPE_OBJECT):
            if it.Name().startswith('Box_') and it.Name() != 'Box_Template':
                it.Delete()
        for it in RDK.ItemList(ITEM_TYPE_FRAME):
            if it.Name().startswith('Carton_') and '_Full_' in it.Name():
                it.Delete()
        self.template.setParentStatic(self.station)
        self.template.setVisible(False)
        self.r1.robot.setJoints(self.t[R1['approach']].Joints())
        for c in COLORS:
            self.packers[c].robot.setJoints(self.t[packer_targets(c)['approach']].Joints())
        RDK.Render(True)

    def prepare(self, colors):
        self.reset()
        sp = self.sp
        for r in [self.r1] + list(self.packers.values()):
            r.robot.setPoseFrame(r.frame)
            r.robot.setPoseTool(r.tool)
            r.robot.setSpeed(sp['lin'], sp['joint'], sp['lin_acc'], sp['joint_acc'])
        pin = self.t[R1['pick']].PoseAbs()
        self.input = Conveyor(self.c0_frame, pin[0, 3], y=pin[1, 3])
        self.lines = {}
        for c in COLORS:
            line = Conveyor(self.get(LINES[c]['frame'], ITEM_TYPE_FRAME),
                            self.t[packer_targets(c)['pick']].PoseAbs()[0, 3])
            line.load_x = self.t[LINES[c]['r1_drop']].PoseAbs()[0, 3]
            self.lines[c] = line
        self.queue = list(colors)
        self.r1_box = None
        self.next_idx = 1
        x = self.input.stop_x
        while self.queue and x >= INPUT_ENTRY_X:
            self.spawn(x)
            x -= INPUT_SPACING
        self.RDK.setCollisionActive(COLLISION_OFF)

    def spawn(self, x):
        color = self.queue.pop(0)
        self.RDK.Copy(self.template)
        item = self.RDK.Paste(self.c0_frame)
        item.setName('Box_%03d_%s' % (self.next_idx, color.capitalize()))
        item.setColor(LINES[color]['rgb'])
        item.setVisible(True)
        item.setPoseAbs(transl(x, self.input.y, INPUT_BELT_TOP + REST_GAP))
        b = Box(color, item)
        b.x = x
        self.input.boxes.append(b)
        self.next_idx += 1

    def move_conveyors(self, dt):
        items, poses = [], []
        d = self.sp['conveyor'] * dt
        for b in self.input.step(d):
            items.append(b.item)
            poses.append(transl(b.x, self.input.y, INPUT_BELT_TOP + REST_GAP))
        for line in self.lines.values():
            for b in line.step(d):
                p = b.item.PoseAbs()
                p[0, 3] = b.x
                items.append(b.item)
                poses.append(p)
        if items:
            self.RDK.setPosesAbs(items, poses)
        if self.queue and (not self.input.boxes or self.input.boxes[-1].x - INPUT_SPACING >= INPUT_ENTRY_X):
            self.spawn(INPUT_ENTRY_X if self.input.boxes else self.input.stop_x)

    def line_free(self, color):
        line = self.lines[color]
        return not line.locks and all(b.x >= line.load_x + LINE_CLEARANCE for b in line.boxes)

    def downstream_empty(self):
        return all(not self.lines[c].boxes and self.packers[c].idle() and self.cartons[c]['full_since'] is None
                   for c in COLORS)

    def plan_r1(self):
        r1 = self.r1
        if not r1.idle() or self.r1_box is not None or not self.input.lead_at_stop():
            return
        box = self.input.boxes[0]
        if self.args.mode == 'sequential' and not self.downstream_empty():
            return
        if not self.line_free(box.color):
            if not self.r1_waiting:
                self.r1_waiting = True
                self.log('R1 waits, %s line is full' % box.color)
            return
        self.r1_waiting = False
        L = LINES[box.color]
        line = self.lines[box.color]
        T = self.t
        self.r1_box = box

        def attach():
            self.input.boxes.remove(box)
            box.item.setParentStatic(r1.tool)

        def detach():
            box.item.setParentStatic(line.frame)
            box.item.setPoseAbs(settled(box.item.PoseAbs(), OUTPUT_BELT_TOP + REST_GAP))
            box.x = box.item.PoseAbs()[0, 3]
            line.boxes.append(box)
            line.boxes.sort(key=lambda b: -b.x)
            self.log('R1 placed %s on %s' % (box.name, L['frame']))

        def release():
            line.locks.discard('R1')
            self.r1_box = None

        r1.steps = [('call', lambda: self.input.locks.add('R1')),
                    ('movel', T[R1['pick']]), ('call', attach), ('movel', T[R1['approach']]),
                    ('call', lambda: self.input.locks.discard('R1')), ('call', lambda: line.locks.add('R1')),
                    ('movej', T[L['r1_approach']]), ('movel', T[L['r1_drop']]), ('call', detach),
                    ('movel', T[L['r1_approach']]), ('call', release), ('movej', T[R1['approach']])]

    def plan_packer(self, color):
        r = self.packers[color]
        line = self.lines[color]
        carton = self.cartons[color]
        if not r.idle():
            return
        if carton['full_since'] is not None:
            if self.now() - carton['full_since'] >= CARTON_SWAP_S:
                self.swap_carton(color)
            return
        if self.now() < self.blocked_until.get(color, -1):
            return
        if not line.lead_at_stop() or line.locks:
            return
        zones = ZONES[color]
        if any(z in self.zones_held for z in zones):
            return
        self.zones_held.update(zones)
        box = line.boxes[0]
        slot = carton['count']
        pt = packer_targets(color)
        T = self.t
        L = LINES[color]

        def attach():
            line.boxes.remove(box)
            box.item.setParentStatic(r.tool)

        def detach():
            cf = carton['frame']
            box.item.setParentStatic(cf)
            floor = (cf.PoseAbs() * transl(0, 0, CARTON_FLOOR))[2, 3]
            box.item.setPoseAbs(settled(box.item.PoseAbs(), floor + REST_GAP))
            carton['boxes'].append(box)
            carton['count'] += 1
            self.log('%s packed %s, carton %d/4' % (L['robot'], box.name, carton['count']))
            if carton['count'] == 4:
                carton['full_since'] = self.now()
                self.log('%s full' % L['carton'])

        r.steps = [('call', lambda: line.locks.add('packer')),
                   ('movel', T[pt['pick']]), ('call', attach), ('movel', T[pt['approach']]),
                   ('call', lambda: line.locks.discard('packer')),
                   ('movej', T[pt['retract_pick']]), ('movej', T[pt['retract_carton']]),
                   ('movej', T[pt['slot_approach'][slot]]), ('movel', T[pt['slot_drop'][slot]]),
                   ('call', detach), ('movel', T[pt['slot_approach'][slot]]),
                   ('movej', T[pt['retract_carton']]), ('movej', T[pt['retract_pick']]),
                   ('movej', T[pt['approach']]), ('call', lambda: self.zones_held.difference_update(zones))]

    def swap_carton(self, color):
        RDK = self.RDK
        L = LINES[color]
        carton = self.cartons[color]
        cf = carton['frame']
        out = RDK.AddFrame('%s_Full_%02d' % (L['carton'], carton['number']), self.station)
        out.setPoseAbs(transl(FULL_CARTON_STEP * carton['number'], 0, 0) * cf.PoseAbs())
        RDK.Copy(carton['obj'])
        shell = RDK.Paste(out)
        shell.setName('%s_%02d' % (L['carton'], carton['number']))
        shell.setPose(eye(4))
        for b in carton['boxes']:
            rel = invH(cf.PoseAbs()) * b.item.PoseAbs()
            b.item.setParentStatic(out)
            b.item.setPose(rel)
        self.log('%s replaced' % L['carton'])
        carton.update(count=0, boxes=[], full_since=None, number=carton['number'] + 1)

    def done(self):
        return (not self.queue and not self.input.boxes and self.r1_box is None and self.r1.idle()
                and all(not l.boxes for l in self.lines.values())
                and all(p.idle() for p in self.packers.values())
                and all(c['full_since'] is None for c in self.cartons.values()))

    def run(self):
        self.t0 = self.now()
        for c, sec in self.args.block.items():
            self.blocked_until[c] = self.t0 + sec
        last = self.now()
        while not self.done():
            now = self.now()
            self.move_conveyors(now - last)
            last = now
            self.plan_r1()
            for c in COLORS:
                self.plan_packer(c)
            self.r1.tick()
            for c in COLORS:
                self.packers[c].tick()
            time.sleep(0.005)
        self.log('done')


def make_sequence(n, rnd, seed):
    rng = random.Random(seed)
    if rnd:
        return [rng.choice(COLORS) for _ in range(n)]
    seq = [COLORS[i % 3] for i in range(n)]
    rng.shuffle(seq)
    return seq


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--boxes', type=int, default=12)
    ap.add_argument('--random', action='store_true')
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--sequence', default=None)
    ap.add_argument('--mode', choices=['pipelined', 'sequential'], default='pipelined')
    ap.add_argument('--speed', choices=list(SPEEDS), default='normal')
    ap.add_argument('--block', action='append', default=[])
    ap.add_argument('--sim-speed', type=float, default=5.0)
    ap.add_argument('--reset', action='store_true')
    ap.add_argument('--present', action='store_true')
    args = ap.parse_args(argv)
    args.block = {c: float(s) for c, s in (b.split(':') for b in args.block)}

    RDK = Robolink()
    RDK.setRunMode(RUNMODE_SIMULATE)
    RDK.setSimulationSpeed(args.sim_speed)
    if args.present:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import environment
        environment.clean_display()
        RDK.Command('Tree', 'Hidden')
    cell = Cell(RDK, args)
    if args.reset:
        cell.reset()
        return
    seed = args.seed if args.seed is not None else int(time.time()) % 100000
    colors = args.sequence.split(',') if args.sequence else make_sequence(args.boxes, args.random, seed)
    print('Colors: ' + ' '.join(c[0].upper() for c in colors))
    cell.prepare(colors)
    cell.run()


if __name__ == '__main__':
    main()
