"""Robot program of the cell: one FANUC M-20iD/25 with a twin gripper serving the lathe
(OP10), the laser micrometer and the machining centre (OP20) in scenario 1, 2 or 3.

The same program runs on two backends:
  * cell_robodk.RoboDKBackend - the real RoboDK station (simulation clock, real robot
    motion, attach / detach of the part objects, doors, lights, beam collision check)
  * sim_offline.OfflineBackend - no RoboDK: robot motion times from the kinematic model,
    collision check against layout.py, used for long scenario studies and the tests

Every move uses a named joint target from targets.JointTable; every machine action
goes through the PLC interlocks (plc.py).

One cycle (scenario 3; scenarios 1 and 2 skip the parts that do not apply):
  1. gripper A picks the next part: rework tray first (priority), otherwise the infeed
  2. lathe: wait until not running, door opens, B unloads the turned part, J6 +-180,
     A loads the next part, door closes, lathe starts (rework program for tray parts)
  3. (scenarios 2, 3) part lowered through the air jet into the laser micrometer,
     readings at 0 / 60 / 120 deg, mean -> good / rework / scrap
  4. good: VMC: A unloads the finished part, J6 +-180, B loads, VMC starts,
     A places the finished part on the outfeed
     rework: B places the part in the next free tray slot (ID + oversize stored)
     scrap / failed rework: B drops it in the reject bin
"""
import config as C
import process
from plc import PLC, RUNNING, SafetyStop, InterlockError   # noqa: F401  (re-exported)


class Cell:
    def __init__(self, backend, scenario, n_parts, seed=C.DEFAULT_SEED, demo=False, verbose=True):
        self.be = backend
        self.scenario = scenario
        self.seed = seed
        self.demo = demo
        self.verbose = verbose
        self.parts = [process.Part(i + 1, seed, demo) for i in range(n_parts)]
        self.A = None                # part held by gripper A
        self.B = None                # part held by gripper B
        self.n_shipped = 0           # outfeed slot counter
        self.n_rejected = 0          # reject bin pile counter
        self.t0 = None
        self.plc = None

    # ================================================================ helpers
    def say(self, text, status=None):
        """Console line (full) and RoboDK status bar (status, or the same text)."""
        t = self.be.now() - self.t0 if self.t0 is not None else 0.0
        line = f"[{t:7.1f} s] {text}"
        if self.verbose:
            print(line)
        self.be.message(status or text)

    def demo_story(self):
        """What the forced demo parts will do in this scenario (run header)."""
        n = len(self.parts)
        if self.scenario == 3:
            return ", ".join(f"part {i} {s}" for i, s in sorted(C.DEMO_STORY.items()) if i <= n)
        bad = [str(i) for i, d in sorted(C.DEMO_FORCED.items()) if i <= n and abs(d) > C.TOL]
        if not bad:
            return ""
        what = ", not inspected -> shipped" if self.scenario == 1 else " -> reject bin, no rework"
        return f"part{'s' if len(bad) > 1 else ''} {', '.join(bad)} out of tolerance{what}"

    def activity(self, name):
        self.plc.robot_state(self.be.now(), name)

    def scan(self, t):
        """One PLC scan: machine timers, lights, animations, safety monitor."""
        self.plc.scan(t)
        for label, m in self.plc.machines.items():
            self.be.light(label, m.light_state())
        self.be.animate(t, self.plc)
        inside = self.be.robot_inside()
        if inside is not None:
            self.plc.safety_monitor(t, inside)

    def _on_machine_done(self, m, t):
        self.be.set_part_state(m.part)
        self.say(f"{m.label}: {m.program} done ({m.part.name})")

    # ================================================================ primitives
    def grip(self, tool, part):
        self.be.wait(C.DWELL_GRIP)
        self.be.attach(part, tool)
        if tool == "A":
            self.A = part
        else:
            self.B = part

    def release(self, tool, where, k=None):
        part = self.A if tool == "A" else self.B
        self.be.detach(part, where, k)
        self.be.wait(C.DWELL_GRIP)
        if tool == "A":
            self.A = None
        else:
            self.B = None
        return part

    # ================================================================ station programs
    def pick_infeed(self):
        part = self.plc.infeed.pop(0)
        k = (part.id - 1) % (C.GRID_ROWS * C.GRID_COLS)
        self.activity("pick infeed")
        be = self.be
        be.move_j(f"infeed{k}_app_A")
        be.set_tool("A")
        be.move_l(f"infeed{k}_grip_A", "slow")
        self.grip("A", part)
        part.location, part.t_in = "gripper A", be.now()
        be.move_l(f"infeed{k}_app_A", "slow")
        self.say(f"picked {part.name} from the infeed (slot {k + 1})")

    def pick_tray(self, slot):
        part = self.plc.tray.slots[slot][0]
        self.activity("pick tray")
        be = self.be
        be.move_j(f"tray{slot}_app_A")
        be.set_tool("A")
        be.move_l(f"tray{slot}_grip_A", "slow")
        self.plc.tray.take(be.now(), slot)
        self.grip("A", part)
        part.location = "gripper A"
        be.move_l(f"tray{slot}_app_A", "slow")
        self.say(f"picked {part.name} from rework slot {slot + 1} (correction {part.correction:+.4f} mm)")

    def place_outfeed(self):
        part = self.A
        k = self.n_shipped % (C.GRID_ROWS * C.GRID_COLS)
        self.activity("place outfeed")
        be = self.be
        be.move_j(f"outfeed{k}_app_A")
        be.set_tool("A")
        be.move_l(f"outfeed{k}_grip_A", "slow")
        self.release("A", "outfeed", k)
        self.n_shipped += 1
        self.plc.shipped(be.now(), part)
        be.move_l(f"outfeed{k}_app_A", "slow")
        self.say(f"{part.name} -> outfeed")

    def place_tray(self):
        part = self.B
        slot = self.plc.tray.free_slot()
        if slot is None:                       # cannot happen with rework priority (max 1 waiting)
            self.say(f"rework tray full -> {part.name} to the reject bin")
            part.state = "scrap"
            self.be.set_part_state(part)
            return self.place_reject()
        self.activity("place tray")
        be = self.be
        be.move_j(f"tray{slot}_app_B")
        be.set_tool("B")
        be.move_l(f"tray{slot}_grip_B", "slow")
        self.release("B", "tray", slot)
        part.location = f"tray slot {slot + 1}"
        self.plc.tray.put(be.now(), slot, part)
        be.move_l(f"tray{slot}_app_B", "slow")
        self.say(f"{part.name} -> rework slot {slot + 1} (X offset {part.correction:+.4f} mm stored)")

    def place_reject(self):
        part = self.B
        self.activity("place reject")
        be = self.be
        be.move_j("reject_app_B")
        be.set_tool("B")
        be.move_l("reject_grip_B", "slow")
        self.release("B", "reject", self.n_rejected)
        self.n_rejected += 1
        self.plc.rejected(be.now(), part)
        be.move_l("reject_app_B", "slow")
        why = f" ({part.measurements[-1]['reason']})" if part.measurements else ""
        self.say(f"{part.name} -> reject bin{why}")

    def _wait_machine(self, m):
        if m.state == RUNNING:
            self.activity(f"wait {m.label}")
            self.say(f"waiting for the {m.label} ({m.t_end - self.be.now():.0f} s left)")
            self.be.wait_until(lambda: m.state != RUNNING, f"{m.label} cycle")

    def _open(self, m):
        be = self.be
        m.open_door(be.now())
        be.door(m.label, True)
        m.enter(be.now())

    def _close_and_start(self, m, program=None, duration=None):
        be = self.be
        m.leave(be.now())
        m.close_door(be.now())
        be.door(m.label, False)
        if m.part is not None:
            if program is None:
                program, duration = (self.plc.lathe_program(m.part) if m.label == "Lathe"
                                     else ("OP20", C.OP20_TIME))
            m.start(be.now(), program, duration)
            extra = f" (X offset {m.part.correction:+.4f} mm)" if program == "OP10-RW" else ""
            self.say(f"{m.label}: {program} started on {m.part.name}{extra}")

    def serve_lathe(self):
        """Unload the turned part with B (if any) and load A's part (if any)."""
        L, be = self.plc.lathe, self.be
        unload = L.part is not None
        assert not (unload and self.B is not None), "gripper B must be free to unload the lathe"
        first = "B" if unload else "A"
        self.activity("to lathe")
        be.move_j(f"lathe_out_{first}")
        self._wait_machine(L)
        self.activity("lathe swap")
        self._open(L)
        be.set_tool(first)
        be.move_l(f"lathe_in_{first}", "fast")
        if unload:
            be.move_l("lathe_grip_B", "slow")
            self.grip("B", L.part)
            be.wait(C.DWELL_CLAMP)                     # chuck opens
            part = L.unload(be.now())
            part.location = "gripper B"
            be.move_l("lathe_in_B", "slow")            # pull out of the jaws
        last = first
        if self.A is not None:
            if unload:
                be.move_j("lathe_in_A")                # J6 +-180: gripper A in front of the chuck
            be.set_tool("A")
            be.move_l("lathe_grip_A", "slow")          # push into the jaws
            part = self.A
            L.load(be.now(), part)
            be.wait(C.DWELL_CLAMP)                     # chuck closes
            self.release("A", "chuck")
            part.location = "lathe"
            be.move_l("lathe_in_A", "slow")
            last = "A"
        be.set_tool(last)
        be.move_l(f"lathe_out_{last}", "fast")
        self._close_and_start(L)

    def inspect(self):
        """Air blow + laser micrometer. Returns the PLC decision."""
        part, be = self.B, self.be
        self.activity("inspect")
        be.move_j("insp_app_B")
        be.set_tool("B")
        be.air(True)                                   # air jet on: lower the part through it
        be.move_l("insp_meas0_B", "air")
        be.air(False)
        readings = []
        for k, ang in enumerate(C.INSPECT_ANGLES):
            if k:
                be.move_l(f"insp_meas{k}_B", "slow")  # turn about the part axis, stays in the beam
            be.wait(C.DWELL_MEASURE)
            if not be.beam_detect(part):               # virtual sensor: part in the light curtain?
                raise MeasurementError(f"laser micrometer: no part in the beam at {ang:.0f} deg "
                                    f"({part.name}) - measurement refused")
            readings.append(part.read_gauge(ang, k))
        decision = self.plc.inspect(be.now(), part, readings)
        mean = sum(readings) / len(readings)
        why = part.measurements[-1]["reason"]
        be.set_part_state(part)
        self.say(f"{part.name}: Ø{mean:.4f} mm ({' / '.join(f'{r:.4f}' for r in readings)}) "
                 f"-> {decision}: {why}",
                 status=f"{part.name}: Ø{mean:.4f} mm -> {decision}: {why}")
        be.move_l("insp_lift_B", "slow")
        return decision

    def serve_vmc(self):
        """Unload the finished part with A (if any) and load B's part (if any);
        then put the finished part on the outfeed."""
        V, be = self.plc.vmc, self.be
        unload = V.part is not None
        assert self.A is None, "gripper A must be free at the machining centre"
        first = "A" if unload else "B"
        self.activity("to VMC")
        be.move_j(f"vmc_out_{first}")
        self._wait_machine(V)
        self.activity("VMC swap")
        self._open(V)
        be.set_tool(first)
        be.move_l(f"vmc_above_{first}", "fast")
        if unload:
            be.move_l("vmc_grip_A", "slow")
            self.grip("A", V.part)
            be.wait(C.DWELL_CLAMP)                     # vise opens
            part = V.unload(be.now())
            part.location = "gripper A"
            be.move_l("vmc_above_A", "slow")
        last = first
        if self.B is not None:
            if unload:
                be.move_j("vmc_above_B")               # J6 +-180: gripper B above the vise
            be.set_tool("B")
            be.move_l("vmc_grip_B", "slow")
            part = self.B
            V.load(be.now(), part)
            be.wait(C.DWELL_CLAMP)                     # vise closes
            self.release("B", "vise")
            part.location = "VMC"
            be.move_l("vmc_above_B", "slow")
            last = "B"
        be.set_tool(last)
        be.move_l(f"vmc_out_{last}", "fast")
        self._close_and_start(V)
        if self.A is not None:
            self.place_outfeed()

    # ================================================================ main loop
    def next_lathe_part(self):
        """Rework parts have priority over raw parts (scenario 3)."""
        if self.scenario == 3:
            w = self.plc.tray.oldest()
            if w is not None:
                return ("tray", w[0])
        if self.plc.infeed:
            return ("infeed", None)
        return None

    def cycle(self):
        plc = self.plc
        # 1. next part for the lathe into gripper A
        nxt = self.next_lathe_part()
        if self.A is None and nxt is not None:
            if nxt[0] == "tray":
                self.pick_tray(nxt[1])
            else:
                self.pick_infeed()
        # 2. lathe swap
        if self.A is not None or plc.lathe.part is not None:
            self.serve_lathe()
        # 3./4. route the turned part
        if self.B is not None:
            part = self.B
            if self.scenario >= 2:
                decision = self.inspect()
            else:
                decision = process.GOOD                # scenario 1: nobody checks
            if decision == process.GOOD:
                self.serve_vmc()
            elif decision == process.REWORK:
                self.place_tray()
            else:
                self.place_reject()
            return
        # 5. nothing left upstream: drain the machining centre
        if plc.vmc.part is not None and nxt is None and plc.lathe.part is None:
            self.serve_vmc()
            return
        if not plc.all_done() and nxt is None and plc.lathe.part is None and plc.vmc.part is None:
            raise RuntimeError("cell stuck: parts unaccounted for")

    def run(self):
        be = self.be
        self.t0 = be.now()
        self.plc = PLC(self.scenario, self.parts, t0=self.t0)
        for m in self.plc.machines.values():
            m.on_done = self._on_machine_done
        be.attach_plc(self.plc, self.scan)
        be.reset(self.parts)
        story = self.demo_story()
        self.say(f"scenario {self.scenario}: {len(self.parts)} parts, seed {self.seed}"
                 f"{' (demo: ' + story + ')' if self.demo and story else ''}")
        self.activity("start")
        be.move_j("home")
        guard = 0
        while not self.plc.all_done():
            self.cycle()
            guard += 1
            if guard > 10 * len(self.parts) + 10:
                raise RuntimeError("too many cycles - sequencing error")
        self.activity("home")
        be.move_j("home")
        t_end = be.now()
        self.plc.robot_state(t_end, "done")
        k = self.plc.kpis(t_end)
        self.say(f"scenario {self.scenario} finished: {k['good_shipped']} good / {k['shipped']} shipped, "
                 f"{k['rejected']} rejected, {k['defective_shipped']} defective shipped, "
                 f"{k['makespan_s']:.0f} s")
        return self.result(t_end)

    def result(self, t_end):
        return dict(
            scenario=self.scenario, seed=self.seed, demo=self.demo, backend=self.be.name,
            config=dict(op10=C.OP10_TIME, op10_rework=C.OP10_REWORK_TIME, op20=C.OP20_TIME,
                        dev_mean=C.DEV_MEAN, dev_sigma=C.DEV_SIGMA, rework_sigma=C.REWORK_SIGMA,
                        tol=C.TOL),
            kpis=self.plc.kpis(t_end),
            parts=[p.to_dict() for p in self.parts],
            timelines=self.plc.timelines(),
            events=self.plc.log.events,
            backend_report=self.be.report(),
        )


class MeasurementError(RuntimeError):
    """The inspection could not produce a valid measurement (no part in the beam)."""
