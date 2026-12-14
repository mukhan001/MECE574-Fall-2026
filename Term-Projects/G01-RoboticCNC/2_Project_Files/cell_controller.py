"""
cell_controller.py - Event-driven controller of the robotic CNC machine tending cell.

Architecture
  * CncMachine   - one thread per machine, with its own RoboDK API connection.
                   It owns the machine FSM (EMPTY -> LOADING -> MACHINING -> DONE ->
                   UNLOADING -> EMPTY), drives the door mechanism and raises events.
  * EventBus     - thread-safe queue (queue.Queue) between machines and the scheduler.
  * Scheduler    - turns events into robot tasks.
                     policy "dynamic"    : unload before load, oldest request first
                     policy "sequential" : fixed order CNC1, CNC2, CNC1, ... (baseline)
  * RobotSupervisor - the robot FSM (INIT, IDLE, PICK_RAW, PLAN_PATH, MOVE,
                   WAIT_DOOR_OPEN, LOAD, UNLOAD, PLACE, FAULT, FINISHED).
                   Every transfer passes through PLAN_PATH (planner.py) and MOVE.
  * Metrics      - event log, cycle time, robot utilization, machine idle time.

No fixed waits: machining times are random per part and the robot only reacts to
events. Time is measured in SIMULATED seconds (wall time x SIM_SPEED).
"""
import csv
import json
import os
import queue
import random
import threading
import time

from rdk_compat import *   # noqa: F401,F403
import config as C
import layout as L
import collisions
from planner import MotionPlanner


# =============================================================================
# Simulated clock and metrics
# =============================================================================
class SimClock:
    def __init__(self):
        self.t0 = time.time()

    def now(self):
        return (time.time() - self.t0) * C.SIM_SPEED


class Metrics:
    def __init__(self, clock):
        self.clock = clock
        self.lock = threading.Lock()
        self.events = []                       # (t, source, event, detail)
        self.robot_time = {"move": 0.0, "grip": 0.0, "wait": 0.0}
        self.machining = {m: 0.0 for m in C.CNC_ANGLES}
        self.part_flow = {}                    # part -> dict of timestamps

    def log(self, source, event, detail=""):
        with self.lock:
            t = self.clock.now()
            self.events.append((round(t, 2), source, event, detail))
        print("[%8.2f] %-6s %-20s %s" % (t, source, event, detail))

    def add_robot(self, kind, dt_sim):
        with self.lock:
            self.robot_time[kind] += dt_sim

    def add_machining(self, machine, dt_sim):
        with self.lock:
            self.machining[machine] += dt_sim

    def stamp(self, part, key):
        with self.lock:
            self.part_flow.setdefault(part, {})[key] = round(self.clock.now(), 2)


# =============================================================================
# Event bus
# =============================================================================
class EventBus:
    def __init__(self, metrics):
        self.q = queue.Queue()
        self.metrics = metrics

    def publish(self, source, event, detail=""):
        self.metrics.log(source, event, detail)
        self.q.put((self.metrics.clock.now(), event, source))


# =============================================================================
# CNC machine (thread + FSM)
# =============================================================================
class CncMachine(threading.Thread):
    STATES = ("EMPTY", "LOADING", "MACHINING", "DONE", "UNLOADING")

    def __init__(self, name, bus, metrics, machining_times):
        super().__init__(daemon=True, name=name)
        self.name_ = name
        self.idx = name[-1]                     # "1" or "2"
        self.bus, self.metrics = bus, metrics
        self.times = machining_times            # part name -> machining time [s]
        self.cmd = queue.Queue()
        self.lock = threading.Lock()
        self.state = "EMPTY"
        self.door_open = threading.Event()
        self.stop_flag = threading.Event()
        self.part = None

    # ---- called from the robot thread ------------------------------------
    def begin_load(self, rdk=None):
        self._set("LOADING", rdk)

    def start_cycle(self, part):
        self.cmd.put(("START", part))

    def begin_unload(self, rdk=None):
        self._set("UNLOADING", rdk)

    def unloaded(self):
        self.cmd.put(("UNLOADED", None))

    # ---- internals --------------------------------------------------------
    def _set(self, state, rdk=None):
        """Change the machine state. A RoboDK API connection must only be used by the
        thread that opened it, so the robot thread passes its own connection (rdk)."""
        with self.lock:
            self.state = state
        try:
            (rdk or self.rdk).setParam(self.name_ + "_STATE", state)
        except Exception:
            pass

    def _door(self, open_):
        """Slide the door (1T mechanism) open or closed in small steps."""
        self.door_open.clear()
        self.rdk.setParam(self.name_ + "_DOOR", "MOVING")
        a, b = (0.0, C.DOOR_TRAVEL) if open_ else (C.DOOR_TRAVEL, 0.0)
        steps = 12
        for k in range(1, steps + 1):
            v = a + (b - a) * k / steps
            if self.door_mech:
                self.door.setJoints([v])
            elif self.door.Valid():
                self.door.setPose(transl(0, 0, v))
            time.sleep(C.DOOR_TIME / C.SIM_SPEED / steps)
        self.rdk.setParam(self.name_ + "_DOOR", "OPEN" if open_ else "CLOSED")
        if open_:
            self.door_open.set()
            self.bus.publish(self.name_, "DOOR_%s_OPEN" % self.idx)

    def run(self):
        self.rdk = Robolink()                   # own API connection for this thread
        self.door = self.rdk.Item(self.name_ + " Door", ITEM_TYPE_ROBOT)
        self.door_mech = self.door.Valid()
        if not self.door_mech:
            self.door = self.rdk.Item(self.name_ + " Door Slab", ITEM_TYPE_OBJECT)
        self.door_open.set()
        self._set("EMPTY")
        self.bus.publish(self.name_, "CNC_%s_EMPTY" % self.idx)
        while not self.stop_flag.is_set():
            try:
                cmd, part = self.cmd.get(timeout=0.2)
            except queue.Empty:
                continue
            if cmd == "START":
                self.part = part
                self._door(False)
                self._set("MACHINING")
                t_cut = self.times[part]
                self.metrics.log(self.name_, "MACHINING_START", "%s, %.1f s" % (part, t_cut))
                self.metrics.stamp(part, "machining_start")
                time.sleep(t_cut / C.SIM_SPEED)
                self.metrics.add_machining(self.name_, t_cut)
                ptype = part.split("_")[-1]
                it = self.rdk.Item(part, ITEM_TYPE_OBJECT)
                if it.Valid():
                    it.setColor(C.PART_TYPES[ptype]["done"])   # finished parts change colour
                self.metrics.stamp(part, "machining_end")
                self._door(True)
                self._set("DONE")
                self.bus.publish(self.name_, "CNC_%s_DONE" % self.idx, part)
            elif cmd == "UNLOADED":
                self.part = None
                self._set("EMPTY")
                self.bus.publish(self.name_, "CNC_%s_EMPTY" % self.idx)


# =============================================================================
# Scheduler
# =============================================================================
class Scheduler:
    def __init__(self, bus, policy, n_parts):
        self.bus, self.policy = bus, policy
        self.pending = []                 # [kind, machine, t_request]
        self.raw_left = n_parts
        self.order = list(C.CNC_ANGLES.keys())
        self.seq_idx = 0
        self.busy = {m: False for m in self.order}   # machine holds a part (loaded or done)

    def _absorb(self, t, event, source):
        if event.endswith("_DONE"):
            self.pending.append(["UNLOAD", source, t])
        elif event.endswith("_EMPTY"):
            self.busy[source] = False
            if self.raw_left > 0:
                self.pending.append(["LOAD", source, t])

    def _drain(self, block):
        try:
            item = self.bus.q.get(timeout=0.5) if block else self.bus.q.get_nowait()
            self._absorb(*item)
            while True:
                self._absorb(*self.bus.q.get_nowait())
        except queue.Empty:
            pass

    def _take(self, task):
        self.pending.remove(task)
        if task[0] == "LOAD":
            self.raw_left -= 1
            self.busy[task[1]] = True
        return task[0], task[1]

    def next_task(self, finished):
        """Block until there is something for the robot to do; None when the job is complete."""
        self._drain(False)
        while True:
            if finished():
                return None
            if self.policy == "dynamic":
                if self.raw_left <= 0:            # no raw parts left: drop stale LOAD requests
                    self.pending = [p for p in self.pending if p[0] != "LOAD"]
                if self.pending:
                    unloads = [p for p in self.pending if p[0] == "UNLOAD"]
                    pool = unloads if unloads else self.pending       # unload has priority
                    return self._take(min(pool, key=lambda p: p[2]))  # oldest first
            else:  # sequential baseline: serve machines in a fixed order
                m = self.order[self.seq_idx % len(self.order)]
                mine = [p for p in self.pending if p[1] == m]
                unl = [p for p in mine if p[0] == "UNLOAD"]
                if unl:
                    return self._take(unl[0])
                ld = [p for p in mine if p[0] == "LOAD"]
                if ld and self.raw_left > 0:
                    self.seq_idx += 1
                    return self._take(ld[0])
                if not self.busy[m] and self.raw_left == 0:
                    self.seq_idx += 1             # nothing left for this machine
                    continue
            self._drain(True)


# =============================================================================
# Robot supervisor FSM
# =============================================================================
class RobotSupervisor:
    def __init__(self, RDK, policy):
        self.RDK = RDK
        self.policy = policy
        self.clock = SimClock()
        self.metrics = Metrics(self.clock)
        self.bus = EventBus(self.metrics)
        self.parts = L.part_list()
        rng = random.Random(C.RANDOM_SEED)
        self.mtimes = {n: C.PART_TYPES[t]["t_mean"] * rng.uniform(1 - C.TIME_SPREAD, 1 + C.TIME_SPREAD)
                       for n, t in self.parts}
        self.robot = self._find_robot()
        self.tool = self.RDK.ItemList(ITEM_TYPE_TOOL)[0]
        self.root = RDK.ActiveStation()
        self.planner = MotionPlanner(RDK, self.robot, log=lambda s: self.metrics.log("PLAN", "INFO", s))
        self.machines = {m: CncMachine(m, self.bus, self.metrics, self.mtimes) for m in C.CNC_ANGLES}
        self.sched = Scheduler(self.bus, policy, len(self.parts))
        self.state = "INIT"
        self.held = None
        self.in_slot = 0
        self.out_slot = 0
        self.done = 0

    # ---------------------------------------------------------------- helpers
    def _find_robot(self):
        for r in self.RDK.ItemList(ITEM_TYPE_ROBOT):
            if C.ROBOT_NAME_KEYWORD.lower() in r.Name().lower():
                return r
        raise RuntimeError("Robot not found in the station")

    def _set_state(self, s):
        if s != self.state:
            self.metrics.log("ROBOT", "STATE", "%s -> %s" % (self.state, s))
        self.state = s
        self.RDK.setParam("ROBOT_STATE", s)

    def _seed(self, ang):
        j = list(self.home)
        j[0] = max(-179.0, min(179.0, ang))
        return j

    def _station_joints(self, st, slot=None):
        """[transit, above, grasp] joints of a station (cached)."""
        key = (st, slot)
        if key not in self.jcache:
            ang = L.station_angle(st)
            chain = L.approach_chain(st, slot)
            js, prev = [], self._seed(ang)
            for pt in chain:
                j = self.planner.ik(pt, ang, prev)
                if j is None:
                    raise RuntimeError("Unreachable: %s slot %s point %s" % (st, slot, pt))
                js.append(j)
                prev = j
            self.jcache[key] = js
        return self.jcache[key]

    def _move(self, joints_list, linear=False):
        t = time.time()
        for j in joints_list:
            if linear:
                self.robot.MoveL(j)
            else:
                self.robot.MoveJ(j)
        self.metrics.add_robot("move", (time.time() - t) * C.SIM_SPEED)
        self.cur_j = list(joints_list[-1])

    def _grip(self, part, attach, parent=None):
        t = time.time()
        it = self.RDK.Item(part, ITEM_TYPE_OBJECT)
        if attach:
            it.setParentStatic(self.tool)
        else:
            it.setParentStatic(parent if parent is not None else self.root)
        time.sleep(C.GRIP_TIME / C.SIM_SPEED)           # gripper closing / opening
        self.metrics.add_robot("grip", (time.time() - t) * C.SIM_SPEED)

    def _service(self, st, slot, action):
        """Standby -> above -> grasp, grip/release, -> above -> standby."""
        tr, above, grasp = self._station_joints(st, slot)
        self._move([above, grasp], linear=True)
        action()
        self._move([above, tr], linear=True)

    def finished(self):
        return self.done >= len(self.parts) and self.held is None

    # ---------------------------------------------------------------- reset
    def reset_cell(self):
        RDK = self.RDK
        for i, (name, ptype) in enumerate(self.parts):
            it = RDK.Item(name, ITEM_TYPE_OBJECT)
            if it.Valid():
                it.setParent(self.root)
                p = L.slot_point("INPUT", i)
                it.setPose(transl(p[0], p[1], p[2] + 0.5))
                it.setColor(C.PART_TYPES[ptype]["raw"])
        for m in C.CNC_ANGLES:
            d = RDK.Item(m + " Door", ITEM_TYPE_ROBOT)
            if d.Valid():
                d.setJoints([C.DOOR_TRAVEL])
            else:
                s = RDK.Item(m + " Door Slab", ITEM_TYPE_OBJECT)
                if s.Valid():
                    s.setPose(transl(0, 0, C.DOOR_TRAVEL))
            RDK.setParam(m + "_STATE", "EMPTY")
            RDK.setParam(m + "_DOOR", "OPEN")
        RDK.setParam("PARTS_DONE", "0")
        self.home = list(self.robot.JointsHome().list()[:6])
        self.robot.setJoints(self.home)
        self.robot.setPoseTool(self.tool)
        RDK.setCollisionActive(COLLISION_OFF)
        collisions.configure(RDK)

    # ---------------------------------------------------------------- FSM
    def run(self):
        RDK, rb = self.RDK, self.robot
        RDK.setSimulationSpeed(C.SIM_SPEED)
        rb.setSpeed(C.LINEAR_SPEED, C.JOINT_SPEED)
        rb.setRounding(C.BLEND_MM)
        self.jcache = {}
        goal = None
        after_move = None
        task = None

        while self.state not in ("FINISHED", "FAULT_STOP"):
            s = self.state
            try:
                if s == "INIT":
                    self.reset_cell()
                    # pre-compute station joints and plan every transfer once
                    stations = list(C.CNC_ANGLES) + ["INPUT", "OUTPUT"]
                    for st in stations:
                        self._station_joints(st, 0 if st in ("INPUT", "OUTPUT") else None)
                    self.cur_key = "INPUT"
                    self.cur_j = self._station_joints("INPUT", 0)[0]
                    rb.setJoints(self.cur_j)
                    RDK.ShowMessage("Planning collision-free transfers ...", False)
                    for a in stations:
                        for b in stations:
                            if a != b:
                                self.planner.plan(a, self._station_joints(a, 0 if a in ("INPUT", "OUTPUT") else None)[0],
                                                  b, L.transit_point(b), L.station_angle(b),
                                                  on_event=lambda e, d: self.metrics.log("PLAN", e, d),
                                                  goal_j=self._station_joints(b, 0 if b in ("INPUT", "OUTPUT") else None)[0])
                    rb.setJoints(self.cur_j)
                    # start the clock and the machines only now
                    self.clock.t0 = time.time()
                    self.metrics.events = []
                    for m in self.machines.values():
                        m.start()
                    RDK.ShowMessage("Cell running (%s controller)" % self.policy, False)
                    self._set_state("IDLE")

                elif s == "IDLE":
                    t = time.time()
                    task = self.sched.next_task(self.finished)
                    self.metrics.add_robot("wait", (time.time() - t) * C.SIM_SPEED)
                    if task is None:
                        self._set_state("FINISHED")
                        continue
                    kind, m = task
                    self.metrics.log("SCHED", "TASK", "%s %s" % (kind, m))
                    if kind == "LOAD":
                        goal, after_move = "INPUT", "PICK_RAW"
                    else:
                        goal, after_move = m, "WAIT_DOOR_OPEN"
                    self._set_state("PLAN_PATH")

                elif s == "PLAN_PATH":
                    if goal == self.cur_key:
                        self.path = []
                    else:
                        self.path = self.planner.plan(
                            self.cur_key, self.cur_j, goal, L.transit_point(goal), L.station_angle(goal),
                            on_event=lambda e, d: self.bus.publish("PLAN", e, d),
                            goal_j=self._station_joints(goal, 0 if goal in ("INPUT", "OUTPUT") else None)[0])
                    self._set_state("MOVE" if self.path is not None else "FAULT")

                elif s == "MOVE":
                    if self.path:
                        self._move(self.path)
                    self.cur_key = goal
                    self._set_state(after_move)

                elif s == "PICK_RAW":
                    part = self.parts[self.in_slot][0]
                    self._service("INPUT", self.in_slot, lambda: self._grip(part, True))
                    self.held = part
                    self.metrics.stamp(part, "picked")
                    self.in_slot += 1
                    goal, after_move = task[1], "WAIT_DOOR_OPEN"
                    self._set_state("PLAN_PATH")

                elif s == "WAIT_DOOR_OPEN":
                    t = time.time()
                    self.machines[task[1]].door_open.wait()
                    self.metrics.add_robot("wait", (time.time() - t) * C.SIM_SPEED)
                    self._set_state("LOAD" if self.held else "UNLOAD")

                elif s == "LOAD":
                    mach = self.machines[task[1]]
                    mach.begin_load(self.RDK)
                    part = self.held
                    self._service(task[1], None, lambda: self._grip(part, False))
                    self.held = None
                    self.bus.publish("ROBOT", "START_CYCLE_%s" % mach.idx, part)
                    mach.start_cycle(part)
                    self._set_state("IDLE")

                elif s == "UNLOAD":
                    mach = self.machines[task[1]]
                    mach.begin_unload(self.RDK)
                    part = mach.part

                    def grab():
                        self._grip(part, True)
                    self._service(task[1], None, grab)
                    self.held = part
                    mach.unloaded()
                    goal, after_move = "OUTPUT", "PLACE"
                    self._set_state("PLAN_PATH")

                elif s == "PLACE":
                    part = self.held
                    self._service("OUTPUT", self.out_slot, lambda: self._grip(part, False))
                    self.held = None
                    self.out_slot += 1
                    self.done += 1
                    self.metrics.stamp(part, "finished")
                    RDK.setParam("PARTS_DONE", str(self.done))
                    self._set_state("IDLE")

                elif s == "FAULT":
                    self.metrics.log("ROBOT", "FAULT", "no collision-free path to %s" % goal)
                    RDK.ShowMessage("FAULT: no collision-free path to %s. Move the obstacle and run again." % goal)
                    self._set_state("FAULT_STOP")
            except Exception as e:  # any API error -> FAULT, keep the log
                self.metrics.log("ROBOT", "EXCEPTION", repr(e))
                self._set_state("FAULT")

        for m in self.machines.values():
            m.stop_flag.set()
        return self.report()

    # ---------------------------------------------------------------- results
    def report(self):
        mk = self.clock.now()
        rt = self.metrics.robot_time
        busy = rt["move"] + rt["grip"]
        summary = {
            "controller": self.policy,
            "parts_finished": self.done,
            "makespan_s": round(mk, 1),
            "cycle_time_per_part_s": round(mk / max(self.done, 1), 1),
            "robot_move_s": round(rt["move"], 1),
            "robot_grip_s": round(rt["grip"], 1),
            "robot_utilization_pct": round(100 * busy / mk, 1) if mk else 0,
            "machining_s": {m: round(v, 1) for m, v in self.metrics.machining.items()},
            "machine_idle_s": {m: round(mk - v, 1) for m, v in self.metrics.machining.items()},
            "machine_utilization_pct": {m: round(100 * v / mk, 1) for m, v in self.metrics.machining.items()},
            "machining_times_s": {k: round(v, 1) for k, v in self.mtimes.items()},
            "sim_speed": C.SIM_SPEED,
            "plans": self.planner.records,
        }
        out = os.path.join(C.project_dir(self.RDK), C.RESULTS_SUBDIR)
        os.makedirs(out, exist_ok=True)
        with open(os.path.join(out, "%s_summary.json" % self.policy), "w") as f:
            json.dump(summary, f, indent=2)
        with open(os.path.join(out, "%s_events.csv" % self.policy), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_sim_s", "source", "event", "detail"])
            w.writerows(self.metrics.events)
        with open(os.path.join(out, "%s_parts.csv" % self.policy), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["part", "picked", "machining_start", "machining_end", "finished"])
            for p, d in self.metrics.part_flow.items():
                w.writerow([p, d.get("picked"), d.get("machining_start"), d.get("machining_end"), d.get("finished")])
        msg = ("%s controller: %d parts in %.1f s  |  robot utilization %.1f %%  |  idle CNC1 %.1f s, CNC2 %.1f s"
               % (self.policy, self.done, mk, summary["robot_utilization_pct"],
                  summary["machine_idle_s"].get("CNC1", 0), summary["machine_idle_s"].get("CNC2", 0)))
        print(msg)
        self.RDK.ShowMessage(msg, False)
        return summary


def run(policy="dynamic"):
    RDK = Robolink()
    sup = RobotSupervisor(RDK, policy)
    return sup.run()
