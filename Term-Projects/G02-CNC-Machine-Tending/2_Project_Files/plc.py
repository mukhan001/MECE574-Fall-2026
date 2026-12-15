"""Virtual PLC of the cell.

It owns everything a real cell PLC owns:
  * the machine state machines (EMPTY -> RUNNING -> DONE -> EMPTY) and cycle timers
  * the door interlocks (every rule raises InterlockError when it is broken)
  * the quality decision and part tracking (ID, readings, rework count, tray slots)
  * an independent safety monitor: robot geometry inside a machine whose door is not
    open, or that is running, is an immediate stop (SafetyStop)
  * the event log, state timelines and the KPIs used to compare the scenarios

The robot program (cell.py) only asks the PLC for permission and reports what it did.
"""
import config as C
import process

EMPTY, RUNNING, DONE = "EMPTY", "RUNNING", "DONE"
CLOSED, OPEN = "CLOSED", "OPEN"


class InterlockError(RuntimeError):
    pass


class SafetyStop(RuntimeError):
    pass


class EventLog:
    def __init__(self):
        self.events = []
        self.listeners = []

    def __call__(self, t, src, ev, **data):
        e = dict(t=round(t, 3), src=src, ev=ev, **data)
        self.events.append(e)
        for f in self.listeners:
            f(e)
        return e


class Timeline:
    """Piecewise-constant state history: [(t0, t1, state)]."""

    def __init__(self, t0, state):
        self.items = [[t0, None, state]]

    def set(self, t, state):
        if self.items[-1][2] == state:
            return
        self.items[-1][1] = t
        self.items.append([t, None, state])

    def close(self, t):
        self.items[-1][1] = t

    def total(self, state, t_end=None):
        tot = 0.0
        for a, b, s in self.items:
            if s == state:
                tot += (b if b is not None else t_end) - a
        return tot


class Machine:
    def __init__(self, label, op, log, t0):
        self.label, self.op, self.log = label, op, log
        self.state = EMPTY
        self.door = CLOSED
        self.part = None
        self.program = None
        self.t_start = self.t_end = None
        self.robot_inside = False
        self.cycles = 0
        self.rework_cycles = 0
        self.run_time = 0.0
        self.rework_time = 0.0
        self.timeline = Timeline(t0, EMPTY)
        self.on_done = None          # callback(machine, t) -> visual update

    # ------------------------------------------------------------ scan
    def scan(self, t):
        if self.state == RUNNING and t >= self.t_end - 1e-9:
            self._complete(self.t_end)

    def _complete(self, t):
        p = self.part
        self.state = DONE
        self.timeline.set(t, DONE)
        dur = self.t_end - self.t_start
        self.run_time += dur
        if self.program == "OP10-RW":
            self.rework_time += dur
            self.rework_cycles += 1
        else:
            self.cycles += 1
        if self.op == "OP10":
            p.passes += 1
            p.state = "turned"
        else:
            p.state = "finished"
        p.ops.append(self.program)
        self.log(t, self.label, "cycle_done", part=p.id, program=self.program)
        if self.on_done:
            self.on_done(self, t)

    def next_event(self):
        return self.t_end if self.state == RUNNING else None

    # ------------------------------------------------------------ interlocks
    def open_door(self, t):
        if self.state == RUNNING:
            raise InterlockError(f"{self.label}: door may not open while the machine is running")
        if self.door != OPEN:
            self.door = OPEN
            self.log(t, self.label, "door_open")

    def close_door(self, t):
        if self.robot_inside:
            raise InterlockError(f"{self.label}: door may not close while the robot is inside")
        if self.door != CLOSED:
            self.door = CLOSED
            self.log(t, self.label, "door_closed")

    def enter(self, t):
        """Robot asks to enter the machine."""
        if self.door != OPEN:
            raise InterlockError(f"{self.label}: robot may not enter, door is {self.door}")
        if self.state == RUNNING:
            raise InterlockError(f"{self.label}: robot may not enter a running machine")
        self.robot_inside = True
        self.log(t, self.label, "robot_in")

    def leave(self, t):
        self.robot_inside = False
        self.log(t, self.label, "robot_out")

    def unload(self, t):
        if not self.robot_inside or self.state != DONE:
            raise InterlockError(f"{self.label}: unload needs robot inside and state DONE (is {self.state})")
        p, self.part = self.part, None
        self.state = EMPTY
        self.program = None
        self.timeline.set(t, EMPTY)
        self.log(t, self.label, "unloaded", part=p.id)
        return p

    def load(self, t, part):
        if not self.robot_inside or self.state != EMPTY or self.part is not None:
            raise InterlockError(f"{self.label}: load needs robot inside and an empty machine")
        self.part = part
        self.log(t, self.label, "loaded", part=part.id)

    def start(self, t, program, duration):
        if self.door != CLOSED:
            raise InterlockError(f"{self.label}: start needs the door closed")
        if self.robot_inside:
            raise InterlockError(f"{self.label}: start with the robot inside")
        if self.part is None or self.state != EMPTY:
            raise InterlockError(f"{self.label}: start needs a loaded part")
        self.state = RUNNING
        self.program = program
        self.t_start, self.t_end = t, t + duration
        self.timeline.set(t, RUNNING)
        self.log(t, self.label, "cycle_start", part=self.part.id, program=program,
                 duration=duration)

    def light_state(self):
        if self.door == OPEN:
            return "OPEN"
        return self.state


class ReworkTray:
    """Numbered slots; the PLC remembers part ID, measured oversize and arrival time."""

    def __init__(self, n, log):
        self.slots = [None] * n
        self.log = log
        self.max_used = 0

    def free_slot(self):
        for i, p in enumerate(self.slots):
            if p is None:
                return i
        return None

    def put(self, t, slot, part):
        assert self.slots[slot] is None
        self.slots[slot] = (part, t)
        self.max_used = max(self.max_used, self.count())
        self.log(t, "tray", "placed", part=part.id, slot=slot + 1, correction=part.correction)

    def oldest(self):
        """(slot, part) waiting longest, or None. Rework parts have priority over raw parts."""
        best = None
        for i, s in enumerate(self.slots):
            if s is not None and (best is None or s[1] < self.slots[best][1]):
                best = i
        return None if best is None else (best, self.slots[best][0])

    def take(self, t, slot):
        part, _ = self.slots[slot]
        self.slots[slot] = None
        self.log(t, "tray", "taken", part=part.id, slot=slot + 1)
        return part

    def count(self):
        return sum(1 for s in self.slots if s is not None)


class PLC:
    def __init__(self, scenario, parts, t0=0.0):
        assert scenario in (1, 2, 3)
        self.scenario = scenario
        self.parts = parts
        self.log = EventLog()
        self.t0 = t0
        self.lathe = Machine("Lathe", "OP10", self.log, t0)
        self.vmc = Machine("VMC", "OP20", self.log, t0)
        self.machines = {"Lathe": self.lathe, "VMC": self.vmc}
        self.tray = ReworkTray(C.TRAY_SLOTS, self.log)
        self.infeed = list(parts)               # raw parts still waiting
        self.outfeed, self.reject = [], []
        self.robot_timeline = Timeline(t0, "idle")
        self.safety_checks = 0

    # ------------------------------------------------------------ scan
    def scan(self, t):
        for m in self.machines.values():
            m.scan(t)

    def next_event(self):
        ts = [m.next_event() for m in self.machines.values()]
        ts = [x for x in ts if x is not None]
        return min(ts) if ts else None

    def safety_monitor(self, t, inside):
        """inside: dict machine label -> True if any robot / gripper / part point is in
        that machine. Independent of the robot program: a breach is an immediate stop."""
        self.safety_checks += 1
        for label, is_in in inside.items():
            m = self.machines[label]
            if is_in and (m.door != OPEN or m.state == RUNNING):
                self.log(t, "safety", "STOP", machine=label, door=m.door, state=m.state)
                raise SafetyStop(f"robot inside the {label} with door {m.door}, machine {m.state}")

    # ------------------------------------------------------------ quality
    def inspect(self, t, part, readings):
        mean = sum(readings) / len(readings)
        decision, dest = process.classify(mean, part, self.scenario)
        why = process.reason(mean, part, self.scenario, decision)     # before rework_count changes
        rec = dict(t=round(t, 3), readings=[round(r, 4) for r in readings], mean=round(mean, 4),
                   decision=decision, after_rework=part.rework_count > 0, reason=why)
        part.measurements.append(rec)
        if decision == process.REWORK:
            part.rework_count += 1
            part.correction = round(-(mean - C.NOMINAL_D), 4)     # X offset for the correction pass
            part.state = "rework"
        elif decision == process.SCRAP:
            part.state = "scrap"
        self.log(t, "gauge", "measured", part=part.id, mean=round(mean, 4), decision=decision, reason=why)
        return decision

    def lathe_program(self, part):
        if part.passes == 1 and part.rework_count == 1:
            return "OP10-RW", C.OP10_REWORK_TIME
        return "OP10", C.OP10_TIME

    # ------------------------------------------------------------ bookkeeping
    def shipped(self, t, part):
        part.destination, part.location, part.t_out = "outfeed", "outfeed", t
        self.outfeed.append(part)
        self.log(t, "outfeed", "shipped", part=part.id, in_tolerance=part.in_tolerance)

    def rejected(self, t, part):
        part.destination, part.location, part.t_out = "reject", "reject", t
        self.reject.append(part)
        self.log(t, "reject", "rejected", part=part.id)

    def all_done(self):
        return all(p.destination is not None for p in self.parts)

    def robot_state(self, t, state):
        self.robot_timeline.set(t, state)

    # ------------------------------------------------------------ KPIs
    def kpis(self, t_end):
        T = t_end - self.t0
        n = len(self.parts)
        for m in self.machines.values():
            m.timeline.close(t_end)
        self.robot_timeline.close(t_end)
        ship = self.outfeed
        good_ship = [p for p in ship if p.in_tolerance]
        bad_ship = [p for p in ship if not p.in_tolerance]
        reworked = [p for p in self.parts if p.rework_count > 0]
        saved = [p for p in reworked if p.destination == "outfeed" and p.in_tolerance]
        first_class = {"GOOD": 0, "REWORK": 0, "SCRAP": 0}
        for p in self.parts:
            d = p.dev_first
            first_class["GOOD" if process.within_tol(d) else ("REWORK" if d > 0 else "SCRAP")] += 1
        t_out = sorted(p.t_out for p in ship)
        steady = (t_out[-1] - t_out[0]) / (len(t_out) - 1) if len(t_out) > 1 else None
        rt = self.robot_timeline
        robot_states = {}
        for a, b, s in rt.items:
            robot_states[s] = robot_states.get(s, 0.0) + (b - a)
        inspected = sum(len(p.measurements) for p in self.parts)
        return dict(
            scenario=self.scenario, parts=n, makespan_s=round(T, 1),
            shipped=len(ship), good_shipped=len(good_ship), defective_shipped=len(bad_ship),
            rejected=len(self.reject), reworked=len(reworked), rework_saved=len(saved),
            first_pass=first_class,
            good_per_hour=round(3600.0 * len(good_ship) / T, 2) if T > 0 else 0.0,
            shipped_per_hour=round(3600.0 * len(ship) / T, 2) if T > 0 else 0.0,
            cycle_time_s=round(steady, 2) if steady else None,
            time_per_good_part_s=round(T / len(good_ship), 2) if good_ship else None,
            scrap_rate=round(len(self.reject) / n, 4),
            yield_good=round(len(good_ship) / n, 4),
            lathe_util=round(self.lathe.timeline.total(RUNNING, t_end) / T, 4),
            lathe_rework_share=round(self.lathe.rework_time / T, 4),
            vmc_util=round(self.vmc.timeline.total(RUNNING, t_end) / T, 4),
            time_per_part_s=round(T / n, 2) if n else None,
            # machine waiting times: DONE = finished, waiting for the robot; EMPTY = idle, no part
            lathe_done_waiting_s=round(self.lathe.timeline.total(DONE, t_end), 1),
            lathe_empty_s=round(self.lathe.timeline.total(EMPTY, t_end), 1),
            vmc_done_waiting_s=round(self.vmc.timeline.total(DONE, t_end), 1),
            vmc_empty_s=round(self.vmc.timeline.total(EMPTY, t_end), 1),
            lathe_wait_robot=round(self.lathe.timeline.total(DONE, t_end) / T, 4),
            lathe_idle=round(self.lathe.timeline.total(EMPTY, t_end) / T, 4),
            vmc_wait_robot=round(self.vmc.timeline.total(DONE, t_end) / T, 4),
            vmc_idle=round(self.vmc.timeline.total(EMPTY, t_end) / T, 4),
            # time cost of inspection: robot time at the micrometer per measurement
            inspect_s_per_part=round(robot_states.get("inspect", 0.0) / inspected, 2) if inspected else 0.0,
            robot_states_s={k: round(v, 1) for k, v in sorted(robot_states.items())},
            measurements=inspected,
            tray_max_used=self.tray.max_used,
        )

    def timelines(self):
        out = {m.label: [[round(a, 2), round(b, 2), s] for a, b, s in m.timeline.items]
               for m in self.machines.values()}
        out["Robot"] = [[round(a, 2), round(b, 2), s] for a, b, s in self.robot_timeline.items]
        return out
