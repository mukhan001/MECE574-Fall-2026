"""RoboDK backend: runs the cell program (cell.py) in the RoboDK station built by
build_station.py.

* Clock: RoboDK simulation time (RDK.SimulationTime), so the machine timers of the
  virtual PLC run at the same speed as the simulated robot.
* Motion: non-blocking MoveJ / MoveL to the named joint targets. While the robot
  moves, the PLC is scanned continuously (machine timers, stack lights, spindle
  animation, safety monitor on the real robot joints).
* Targets: the offline joint table (targets.py) is re-solved with RoboDK's own IK,
  seeded with the offline joints, so both use the same configuration. The station
  is checked against config.py before the run (robot base, kinematics).
* Transfers between stations use the same collision-free routes as the offline
  model (paths.py).
* Parts are real objects: attached to gripper A / B (setParentStatic), released
  into the chuck / vise / tray / outfeed / reject bin, coloured by process state.
  After every release the part must lie within 5 mm of its seat.
* Virtual laser micrometer: RoboDK collision check between the "Laser beam" object
  and the part, cross-checked with the part pose.
"""
import math
import re
import time

import numpy as np
from robodk import robolink
from robodk import robomath as rm

import config as C
import kin
import layout
import paths
import targets as TG
from plc import SafetyStop, InterlockError
from sim_offline import shared_table

SPEEDS = {"fast": C.SPEED_LIN, "slow": C.SPEED_SLOW, "air": C.SPEED_AIR}
DROP_TIME = 1.0                # simulated s for a scrap part to fall into the reject bin
SEAT_TOL_MM = 5.0              # a released part must be this close to its nominal seat
MOVE_TIMEOUT = 120.0           # simulated seconds for one robot move
ANIM_PERIOD = 0.05             # real seconds between animation updates
SPINDLE_DEG_S = 600.0          # lathe spindle animation speed (simulated deg/s)
HEAD_STROKE = 250.0            # VMC spindle head travel while machining (mm)


class RoboDKError(RuntimeError):
    pass


class OperatorStop(Exception):
    """The operator stopped the run (station program "Stop", another scenario started,
    Ctrl+C / SIGTERM). Raised at the next PLC scan after stop_requested is set."""


def to_mat(T):
    return rm.Mat(np.asarray(T, dtype=float).tolist())


def to_np(M):
    return np.array(M.rows, dtype=float)


def _joints6(M):
    v = M.list() if hasattr(M, "list") else list(M)
    return [float(x) for x in v[:6]]


class RoboDKBackend:
    name = "robodk"

    def __init__(self, RDK=None, sim_speed=C.SIM_SPEED):
        self.RDK = RDK if RDK is not None else robolink.Robolink(args=[], quit_on_close=False)
        R = self.RDK
        R.setRunMode(robolink.RUNMODE_SIMULATE)
        # RoboDK must not stop the robot when a held part touches a fixture or the beam:
        # collisions are checked by the planner / offline model and the sensor is queried
        # explicitly with RDK.Collision(beam, part)
        R.setCollisionActive(robolink.COLLISION_OFF)
        R.setSimulationSpeed(sim_speed)
        self.sim_speed = sim_speed
        self._find_items()
        self.base = to_np(self.robot.PoseAbs())         # robot base in the station (world)
        self._check_station()
        self.off = shared_table()                       # offline joint table (planning)
        self.J, self.ik_dev = self._refine_table()
        self.planner = paths.shared_planner(self.off.J["home"])
        self.plc = None
        self.scan_cb = None
        self.tool = "A"
        self.held = {"A": None, "B": None}
        self.door_open = {"Lathe": False, "VMC": False}
        self._light = {}
        self._anim_t = 0.0
        self._spin = None
        self._head = None
        self.moves = 0
        self.vias = 0
        self.sensor_checks = []
        self.seat_errors = []
        self.target_name = None
        self.at = None                 # last joint-table target reached
        self.stop_requested = False    # set by run_cell.py's signal handler

    # ================================================================ station
    def _item(self, name, itype):
        it = self.RDK.Item(name, itype)
        if not it.Valid() or it.Name() != name:     # RDK.Item falls back to the closest name
            raise RoboDKError(f"RoboDK item '{name}' not found - build the station first "
                              f"(python build_station.py)")
        return it

    def _find_items(self):
        O, F = robolink.ITEM_TYPE_OBJECT, robolink.ITEM_TYPE_FRAME
        self.robot = self._item(C.ROBOT_NAME, robolink.ITEM_TYPE_ROBOT)
        self.tools = {"A": self._item(C.TOOL_A, robolink.ITEM_TYPE_TOOL),
                      "B": self._item(C.TOOL_B, robolink.ITEM_TYPE_TOOL)}
        self.parts_frame = self._item("Parts", F)
        self.spindle = self._item("Lathe spindle", F)
        # rest pose of the spindle frame (from config, not from the station, in case a run
        # was interrupted while it was turning): z axis = spindle axis (+y)
        self.spindle_pose = kin.transl(C.X_CHUCK, C.Y_CHUCK_FACE, C.Z_SPINDLE) @ kin.rotx(-math.pi / 2)
        self.doors = {lab: [self._item(f"{lab} door", O), self._item(f"{lab} door frame", O)]
                      for lab in ("Lathe", "VMC")}
        self.lights = {lab: self._item(f"{lab} light", O) for lab in ("Lathe", "VMC")}
        self.beam = self._item("Laser beam", O)
        self.jet = self._item("Air jet", O)
        self.head = self._item("VMC spindle head", O)
        self.part_items = {}
        for it in self.RDK.ItemList(O):
            m = re.fullmatch(r"Part (\d+)", it.Name())
            if m:
                self.part_items[int(m.group(1))] = it
        if not self.part_items:
            raise RoboDKError("no 'Part NN' objects in the station - run build_station.py")

    def _check_station(self):
        """The RoboDK station must match config.py: same robot base and kinematics."""
        worst = 0.0
        for j in ([0, 0, 0, 0, 0, 0], [30, 20, -10, 40, -60, 90], [-120, -10, 30, -90, 45, -150]):
            T_rdk = self.base @ to_np(self.robot.SolveFK(j))
            T_off = TG.robot_base() @ kin.fk(j)
            worst = max(worst, kin.pose_error(T_rdk, T_off)[0])
        self.station_dev_mm = worst
        if worst > 1.0:
            raise RoboDKError(f"station does not match config.py: flange differs by {worst:.1f} mm "
                              f"from the offline model - rebuild it with build_station.py")
        for tool in ("A", "B"):
            e = kin.pose_error(to_np(self.tools[tool].PoseTool()), TG.tcp(tool))
            if e[0] > 0.5 or e[1] > 0.1:
                raise RoboDKError(f"tool {tool} TCP differs from config.py by {e[0]:.1f} mm / {e[1]:.2f} deg")

    def solve(self, T_world, tool, seed):
        """RoboDK IK for a world TCP pose, closest to `seed` (None if unreachable)."""
        flange = np.linalg.inv(self.base) @ T_world @ np.linalg.inv(TG.tcp(tool))
        sol = self.robot.SolveIK(to_mat(flange), list(seed))
        j = _joints6(sol)
        if len(j) < 6:
            return None
        for k in range(6):                       # same turn as the seed for J4 / J6 (+-360)
            for off in (-360.0, 360.0):
                v = j[k] + off
                if abs(v - seed[k]) < abs(j[k] - seed[k]) and kin.LOWER[k] <= v <= kin.UPPER[k]:
                    j[k] = v
        return j

    def _refine_table(self):
        J, worst = {}, 0.0
        for name, q in self.off.J.items():
            T, tool = self.off.pose[name]
            j = self.solve(T, tool, q)
            if j is None:
                raise RoboDKError(f"RoboDK finds no IK solution for target '{name}'")
            d = max(abs(a - b) for a, b in zip(j, q))
            if d > 1.0:
                raise RoboDKError(f"RoboDK IK for '{name}' is another configuration than the "
                                  f"offline model ({d:.1f} deg apart)")
            J[name] = j
            worst = max(worst, d)
        return J, worst

    # ================================================================ wiring / clock
    def attach_plc(self, plc, scan):
        self.plc, self.scan_cb = plc, scan

    def now(self):
        return self.RDK.SimulationTime()

    def _joints(self):
        return _joints6(self.robot.Joints())

    def _loop(self, done, timeout, what):
        """Scan the PLC until done() is true (simulated-time timeout)."""
        t0 = self.now()
        while True:
            self._check_stop()
            t = self.now()
            try:
                self.scan_cb(t)
            except (SafetyStop, InterlockError):
                self.robot.Stop()
                raise
            if done():
                return t
            if t - t0 > timeout:
                self.robot.Stop()
                raise RoboDKError(f"timeout after {timeout:.0f} s: {what}")
            time.sleep(C.SCAN_SLEEP)

    def _check_stop(self):
        if self.stop_requested:
            self.robot.Stop()
            raise OperatorStop("stopped by the operator")

    def halt(self, text):
        """After OperatorStop: robot stopped, machines and parts stay as they are."""
        self.robot.Stop()
        self.air(False)
        self.message(text)

    def reset(self, parts):
        n = len(parts)
        if n > len(self.part_items) or n > C.MAX_PARTS_ROBODK:
            raise RoboDKError(f"{n} parts requested, the station has {len(self.part_items)} "
                              f"(infeed holds {C.MAX_PARTS_ROBODK})")
        self.RDK.Render(False)
        self.robot.Stop()
        self.moves = self.vias = 0
        self.sensor_checks, self.seat_errors = [], []
        for pid, it in sorted(self.part_items.items()):
            it.setParentStatic(self.parts_frame)
            it.setPoseAbs(to_mat(TG.infeed_part((pid - 1) % (C.GRID_ROWS * C.GRID_COLS))))
            it.setColor(layout.PART_COLORS["raw"])
            it.setVisible(pid <= n)
        for lab, items in self.doors.items():
            for it in items:
                it.setPose(to_mat(np.eye(4)))
        self.door_open = {"Lathe": False, "VMC": False}
        self.held = {"A": None, "B": None}
        self._light = {}
        for lab in self.lights:
            self.light(lab, "EMPTY")
        self.air(False)
        self.spindle.setPose(to_mat(self.spindle_pose))
        self.head.setPose(to_mat(np.eye(4)))
        self._spin = self._head = None
        self.robot.setPoseTool(self.tools["A"])
        self.tool = "A"
        self.robot.setJoints(self.J["home"])
        self.target_name = self.at = "home"
        self.RDK.Update()
        self.RDK.Render(True)

    # ================================================================ cosmetics
    def message(self, text):
        self.RDK.ShowMessage(text, False)

    def light(self, label, state):
        if self._light.get(label) != state:
            self.lights[label].setColor(layout.LIGHT_COLORS[state])
            self._light[label] = state

    def animate(self, t, plc):
        """Lathe spindle turns while OP10 runs; VMC spindle head goes down while OP20 runs."""
        rt = time.time()
        if rt - self._anim_t < ANIM_PERIOD:
            return
        self._anim_t = rt
        L, V = plc.lathe, plc.vmc
        if L.state == "RUNNING":
            ang = math.radians(((t - L.t_start) * SPINDLE_DEG_S) % 360.0)
            self.spindle.setPose(to_mat(self.spindle_pose @ kin.rotz(ang)))
            self._spin = ang
        elif self._spin is not None:
            self.spindle.setPose(to_mat(self.spindle_pose))
            self._spin = None
        if V.state == "RUNNING":
            s = (t - V.t_start) / max(1e-6, V.t_end - V.t_start)
            dz = HEAD_STROKE * min(1.0, s / 0.12, (1.0 - s) / 0.12)
            dz += 15.0 * math.sin(2 * math.pi * s * 8) if 0.12 < s < 0.88 else 0.0
            self.head.setPose(to_mat(kin.transl(0, 0, -max(0.0, dz))))
            self._head = dz
        elif self._head is not None:
            self.head.setPose(to_mat(np.eye(4)))
            self._head = None

    def air(self, on):
        self.jet.setVisible(bool(on))

    def set_part_state(self, part):
        if part is not None:
            self.part_items[part.id].setColor(layout.PART_COLORS[part.state])

    def robot_inside(self):
        # offline capsule model of the robot (same kinematics, checked in _check_station)
        held = (self.held["A"] is not None, self.held["B"] is not None)
        return TG.inside_machines(self._joints(), held)

    # ================================================================ parts
    def attach(self, part, tool):
        assert self.held[tool] is None, f"gripper {tool} already holds a part"
        self.part_items[part.id].setParentStatic(self.tools[tool])
        self.held[tool] = part

    def detach(self, part, where, k=None):
        tool = next((t for t in ("A", "B") if self.held[t] is part), None)
        if tool is None:
            raise AssertionError(f"{part.name} is not held")
        it = self.part_items[part.id]
        if where == "chuck":
            parent, seat = self.spindle, TG.chuck_part()
        elif where == "vise":
            parent, seat = self.parts_frame, TG.vise_part()
        elif where == "outfeed":
            parent, seat = self.parts_frame, TG.outfeed_part(k)
        elif where == "tray":
            parent, seat = self.parts_frame, TG.tray_part(k)
        elif where == "reject":
            parent, seat = self.parts_frame, None
        else:
            raise ValueError(where)
        it.setParentStatic(parent)
        self.held[tool] = None
        if seat is not None:
            err = float(np.linalg.norm(to_np(it.PoseAbs())[:3, 3] - seat[:3, 3]))
            self.seat_errors.append(err)
            if err > SEAT_TOL_MM:
                raise RoboDKError(f"{part.name} released {err:.1f} mm away from its seat ({where})")
            it.setPoseAbs(to_mat(seat))
        else:
            self._drop(it, TG.reject_part(k or 0))

    def _drop(self, it, final):
        """Released above the reject bin: falls in (short animation)."""
        P0 = to_np(it.PoseAbs())
        t0 = self.now()
        while True:
            s = min(1.0, (self.now() - t0) / DROP_TIME)
            T = final.copy()
            T[:3, 3] = P0[:3, 3] + (s * s) * (final[:3, 3] - P0[:3, 3])
            if s < 1.0:
                T[:3, :3] = P0[:3, :3]
            it.setPoseAbs(to_mat(T))
            if s >= 1.0:
                return
            self._check_stop()
            time.sleep(C.SCAN_SLEEP)

    def beam_detect(self, part):
        """Virtual sensor: the RoboDK collision check between the laser curtain and the
        part is the part-in-beam signal (config.BEAM_SENSOR). The part pose (whole diameter
        inside the scan field) is the cross-check; both are logged, disagreements reported."""
        it = self.part_items[part.id]
        rdk = self.RDK.Collision(self.beam, it) > 0
        geo = TG.beam_hit(to_np(it.PoseAbs()))
        self.sensor_checks.append(dict(part=part.id, collision=rdk, geometry=geo))
        if rdk != geo:
            self.message(f"laser micrometer cross-check: collision={rdk}, pose={geo} ({part.name})")
        return geo if C.BEAM_SENSOR == "pose" else rdk

    # ================================================================ waits / doors
    def wait(self, dt):
        t_end = self.now() + dt
        self._loop(lambda: self.now() >= t_end, dt + 60.0, f"wait {dt:.1f} s")

    def wait_until(self, pred, label=""):
        def done():
            if pred():
                return True
            if self.plc.next_event() is None:
                raise RuntimeError(f"deadlock: waiting for {label} but nothing is running")
            return False
        self._loop(done, 3600.0, f"waiting for {label}")

    def door(self, label, is_open):
        items = self.doors[label]
        y0, y1 = (0.0, C.DOOR_SLIDE) if is_open else (C.DOOR_SLIDE, 0.0)
        t0 = self.now()

        def step():
            s = min(1.0, (self.now() - t0) / C.DOOR_TIME)
            T = to_mat(kin.transl(0, y0 + s * (y1 - y0), 0))
            for it in items:
                it.setPose(T)
            return s >= 1.0
        self._loop(step, C.DOOR_TIME + 30.0, f"{label} door")
        self.door_open[label] = is_open

    # ================================================================ motion
    def set_tool(self, tool):
        self.robot.setPoseTool(self.tools[tool])
        self.tool = tool

    def _move(self, kind, joints, label, speed="fast"):
        self.robot.setSpeed(SPEEDS[speed], C.SPEED_JOINT, C.ACCEL_LIN, C.ACCEL_JOINT)
        if kind == "J":
            self.robot.MoveJ(list(joints), False)
        else:
            self.robot.MoveL(list(joints), False)
        idle = {"since": None}

        def arrived():
            # Busy() can still read 0 right after a non-blocking move is issued, so the
            # move is finished only when the robot is idle AND at the target joints
            if self.robot.Busy():
                idle["since"] = None
                return False
            got = self._joints()
            if max(abs(a - b) for a, b in zip(got, joints)) <= 0.5:
                return True
            t = self.now()
            if idle["since"] is None:
                idle["since"] = t
            elif t - idle["since"] > 1.0:
                raise RoboDKError(f"robot stopped before reaching '{label}' "
                                  f"({[round(v, 1) for v in got]} vs {[round(v, 1) for v in joints]}) "
                                  f"- was it stopped in RoboDK? Use the Stop / Reset cell programs")
            return False
        self._loop(arrived, MOVE_TIMEOUT, f"move to {label}")
        self.moves += 1
        self.target_name = label

    def move_j(self, name):
        target = self.J[name]
        held = (self.held["A"] is not None, self.held["B"] is not None)
        doors = (self.door_open["Lathe"], self.door_open["VMC"])
        # plan from the table pose of the last target (the robot stands exactly there),
        # so every transfer is planned once and then taken from the planner's cache
        start = self.J[self.at] if self.at in self.J else self._joints()
        vias = self.planner.route(start, target, held, doors)
        for k, v in enumerate(vias):
            self._move("J", v, f"{name} (via {k + 1})")
        self.vias += len(vias)
        self._move("J", target, name)
        self.at = name

    def move_l(self, name, speed="fast"):
        _, tool = self.off.pose[name]
        if tool != self.tool:
            raise RoboDKError(f"MoveL to '{name}' (gripper {tool} target) with gripper "
                              f"{self.tool} active")
        self._move("L", self.J[name], name, speed)
        self.at = name

    # ================================================================ report
    def report(self):
        sc = self.sensor_checks
        return dict(
            sim_speed=self.sim_speed, moves=self.moves, via_moves=self.vias,
            station_vs_model_mm=round(self.station_dev_mm, 3),
            ik_vs_model_deg=round(self.ik_dev, 4),
            sensor_readings=len(sc),
            sensor_collision_hits=sum(1 for s in sc if s["collision"]),
            sensor_disagreements=sum(1 for s in sc if s["collision"] != s["geometry"]),
            max_seat_error_mm=round(max(self.seat_errors), 3) if self.seat_errors else None,
        )
