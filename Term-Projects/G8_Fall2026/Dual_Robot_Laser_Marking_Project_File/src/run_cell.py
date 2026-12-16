"""
run_cell.py - Main cycle of the Dual Robot Laser Marking cell.

For every plate on the infeed:
  1. COLOUR   read the colour data of the RoboDK object (Item.Color()) and
              match it against config.COLOR_TEXT_MAP. No match -> clear status
              message, the plate is left on the infeed (never a random text).
  2. PATH     generate the marking strokes for the selected text in the plate
              frame {P} (text_path.py) and verify they stay in the marking area.
  3. R1 LOAD  R1 picks the plate at its -X edge, the plate is attached to the
              gripper (setParentStatic), R1 places it in the marking pose and
              holds it -> signal SIG_PLATE_READY = 1.
  4. R2 MARK  waits for SIG_PLATE_READY; approaches (MoveJ), marks every stroke
              with MoveL (laser ON), laser OFF + lift between strokes,
              retracts and returns home outside the shared zone
              -> signal SIG_R2_CLEAR = 1.
  5. R1 UNLOAD waits for SIG_R2_CLEAR and R2 outside the zone; carries the plate
              to the outfeed, detaches it (setParentStatic to the slot frame)
              and returns home.
Every move is tested before execution (IK, joint limits, MoveJ_Test /
MoveL_Test with collision checking ON). The same moves are recorded as RoboDK
programs (Plate_xx_R1_Load / R2_Mark / R1_Unload) whose Update() gives the
estimated cycle time. Results are written to logs/run_cell_<time>.json.
"""
import math
import os
import shutil
import sys
import time


def _src_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    if os.path.isfile(os.path.join(here, "config.py")):
        return here
    from robodk import robolink
    return os.path.join(robolink.Robolink().getParam("PATH_OPENSTATION"), "src")


SRC = _src_dir()
sys.dont_write_bytecode = True                       # always use the current .py files
shutil.rmtree(os.path.join(SRC, "__pycache__"), ignore_errors=True)
sys.path.insert(0, SRC)


class _Tee:
    """Copy everything printed to logs/run_cell_console.txt as well (the
    embedded RunCell item has no visible console)."""
    def __init__(self, stream, path):
        self.stream, self.f = stream, open(path, "w", buffering=1)

    def write(self, s):
        self.f.write(s)
        if self.stream is not None:
            try:
                self.stream.write(s)
            except Exception:
                pass

    def flush(self):
        self.f.flush()
        if self.stream is not None:
            try:
                self.stream.flush()
            except Exception:
                pass


if __name__ == "__main__":
    _logdir = os.path.join(os.path.dirname(SRC), "logs")
    os.makedirs(_logdir, exist_ok=True)
    sys.stdout = _Tee(sys.stdout, os.path.join(_logdir, "run_cell_console.txt"))
    sys.stderr = sys.stdout

from robodk import robolink, robomath
from robodk.robomath import transl, Mat, invH, eye

import config
import cell
import text_path
from cell import MotionError


# ---------------------------------------------------------------------------
# Colour classification
# ---------------------------------------------------------------------------

def classify_color(rgba):
    """Return (entry, distance) of the closest reference colour, or (None, d)."""
    rgb = rgba[:3]
    best, best_d = None, float("inf")
    for entry in config.COLOR_TEXT_MAP:
        d = math.sqrt(sum((a - b) ** 2 for a, b in zip(rgb, entry["rgb"])))
        if d < best_d:
            best, best_d = entry, d
    if best_d > config.COLOR_MATCH_TOLERANCE:
        return None, best_d
    return best, best_d


# ---------------------------------------------------------------------------
# Program recorder (RoboDK programs for cycle time + export)
# ---------------------------------------------------------------------------

class ProgramRecorder:
    def __init__(self, RDK, world, plate_name):
        self.RDK, self.world, self.plate = RDK, world, plate_name
        self.frame = RDK.AddFrame("Targets_" + plate_name, world)
        self.frame.setPose(robomath.eye())
        self.frame.setVisible(False)
        self.progs = {}
        self.n = 0

    def new(self, phase, agent, speed):
        p = self.RDK.AddProgram("%s_%s" % (self.plate, phase), agent.robot)
        p.setPoseFrame(self.world)
        p.setPoseTool(agent.tool)
        p.setSpeed(speed)
        self.progs[phase] = p
        return p

    def move(self, phase, agent, kind, T, q, name):
        self.n += 1
        t = self.RDK.AddTarget("%s_%03d_%s" % (self.plate[-2:], self.n, name), self.frame, agent.robot)
        t.setPose(T)
        t.setJoints(q)
        p = self.progs[phase]
        if kind == "L":
            p.MoveL(t)
        else:
            p.MoveJ(t)

    def speed(self, phase, v):
        self.progs[phase].setSpeed(v)

    def do(self, phase, name, value):
        self.progs[phase].setDO(name, value)

    def comment(self, phase, txt):
        self.progs[phase].RunInstruction(txt, robolink.INSTRUCTION_COMMENT)

    def estimate(self):
        out = {}
        for phase, p in self.progs.items():
            p.ShowTargets(False)
            ok_ins, t, dist, ratio, msg = p.Update(robolink.COLLISION_OFF)
            out[phase] = {"time_s": round(t, 2), "tcp_distance_mm": round(dist, 1),
                          "valid_ratio": ratio, "instructions_ok": ok_ins, "msg": msg}
        return out


# ---------------------------------------------------------------------------
# Cell controller
# ---------------------------------------------------------------------------

class Cell:
    def __init__(self, RDK):
        self.RDK = RDK
        self.log = cell.CycleLog(RDK)
        it = lambda n, t=None: cell.item(RDK, n, t)
        self.world = it("World_Ref", robolink.ITEM_TYPE_FRAME)
        self.mark_frame = it("Mark_Frame", robolink.ITEM_TYPE_FRAME)
        self.r1 = it(config.R1_NAME, robolink.ITEM_TYPE_ROBOT)
        self.r2 = it(config.R2_NAME, robolink.ITEM_TYPE_ROBOT)
        self.grip = it("R1_EdgeGripper", robolink.ITEM_TYPE_TOOL)
        self.laser = it("R2_LaserHead", robolink.ITEM_TYPE_TOOL)
        self.beam = it("R2_LaserBeam")
        self.a1 = cell.RobotAgent(RDK, self.r1, self.grip, self.world, self.log, "R1")
        self.a2 = cell.RobotAgent(RDK, self.r2, self.laser, self.world, self.log, "R2")
        self.laser_on = False
        self.laser_switches = 0
        self.move_laser_states = []        # (phase, kind, laser_on) for validation
        RDK.setCollisionActive(robolink.COLLISION_ON if config.CHECK_COLLISIONS else robolink.COLLISION_OFF)
        RDK.setSimulationSpeed(config.SIMULATION_SPEED)

    # --- signals / laser ------------------------------------------------------
    def signal(self, name, value):
        self.RDK.setParam(name, str(value))
        self.log.event("PLC", "signal", "%s = %s" % (name, value))

    def wait_signal(self, name, value, who, timeout=30.0):
        t0 = time.time()
        def current():
            v = self.RDK.getParam(name)          # RoboDK returns numbers as float
            try:
                return float(v)
            except (TypeError, ValueError):
                return None
        while current() != float(value):
            if time.time() - t0 > timeout:
                raise MotionError("%s: timeout waiting for %s = %s" % (who, name, value))
            time.sleep(0.05)
        self.log.event(who, "wait", "%s = %s received" % (name, value))

    def set_laser(self, on):
        if on == self.laser_on:
            return
        self.laser_on = on
        self.laser_switches += 1
        self.beam.setVisible(on)
        self.RDK.setParam("LASER_ON", "1" if on else "0")

    # --- one move with recording -----------------------------------------------
    def mv(self, agent, rec, phase, kind, T, name, q_target=None):
        q = agent.move(kind, T, name, q_target=q_target)
        rec.move(phase, agent, kind, T, q, name)
        self.move_laser_states.append((phase, kind, self.laser_on))
        return q

    # --- phases ------------------------------------------------------------------
    def r1_load(self, plate, rec):
        a = self.a1
        rec.new("R1_Load", a, config.R1_LINEAR_SPEED)
        self.r1.setSpeed(config.R1_LINEAR_SPEED, config.R1_JOINT_SPEED, config.R1_LINEAR_ACCEL, config.R1_JOINT_ACCEL)
        T_W_P = plate.PoseAbs()
        G = cell.T_P_G()
        grasp = T_W_P * G
        pre = grasp * transl(0, 0, -config.GRIP_APPROACH)
        lift = transl(0, 0, config.LIFT_HEIGHT) * grasp
        T_W_M = self.mark_frame.PoseAbs()
        mark = T_W_M * G
        mark_pre = transl(0, 0, config.LIFT_HEIGHT) * mark
        self.mv(a, rec, "R1_Load", "J", pre, "PickApproach")
        self.mv(a, rec, "R1_Load", "L", grasp, "Grasp")
        plate.setParentStatic(self.grip)                     # attach plate to the gripper TCP
        rec.comment("R1_Load", "Attach %s to R1_EdgeGripper (close jaws)" % plate.Name())
        rec.do("R1_Load", "GRIPPER_CLOSE", 1)
        self.log.event("R1", "attach", "%s attached to R1_EdgeGripper" % plate.Name())
        self.mv(a, rec, "R1_Load", "L", lift, "PickLift")
        self.mv(a, rec, "R1_Load", "J", mark_pre, "MarkApproach")
        self.mv(a, rec, "R1_Load", "L", mark, "MarkHold")
        # plate is now held still in the marking pose -> update Mark_Frame with
        # the ACTUAL plate pose (what R2 will use) and report the offset
        T_actual = plate.PoseAbs()
        err = (invH(T_W_M) * T_actual).Pos()
        self.log.data.setdefault("mark_pose_error_mm", []).append([round(v, 4) for v in err])
        rec.do("R1_Load", "SIG_PLATE_READY", 1)
        return T_actual

    def r2_mark(self, plate, strokes, T_W_P, rec):
        a = self.a2
        rec.new("R2_Mark", a, config.TRAVEL_SPEED)
        self.r2.setSpeed(config.TRAVEL_SPEED, config.R2_JOINT_SPEED, config.R2_LINEAR_ACCEL, config.R2_JOINT_ACCEL)
        rec.comment("R2_Mark", "WAIT SIG_PLATE_READY = 1")
        L = lambda x, y, z=0.0: T_W_P * cell.T_P_L(x, y, z)
        # Marking trace = separate object "<plate>_Marking" attached to the plate
        # (so it moves with it and the plate's own colour data stays clean).
        # It is created with a tiny seed triangle, then attached to the plate
        # with an IDENTITY pose, so the marking object's frame coincides with
        # the plate frame {P}: all trace geometry is then given directly in
        # plate coordinates. (Tested: setParentStatic would keep the world pose
        # and leave the object frame offset from {P}, which put the traces at
        # the wrong place and caused a false collision with R1.)
        seed = [[0, 0, 0.1], [0.1, 0, 0.1], [0, 0.1, 0.1]]
        marking = self.RDK.AddShape(Mat(seed).tr())
        marking.setName(plate.Name() + "_Marking")
        marking.setParent(plate)
        marking.setPose(eye())
        marking.setColor(list(config.TRACE_COLOR))
        ok1 = self.RDK.setCollisionActivePair(robolink.COLLISION_OFF, marking, plate)
        ok2 = self.RDK.setCollisionActivePair(robolink.COLLISION_OFF, marking, self.grip)
        self.log.event("R2", "info", "marking object created (collision exceptions set: %s, %s)" % (ok1, ok2))
        x0, y0 = strokes[0][0]
        self.mv(a, rec, "R2_Mark", "J", L(x0, y0, config.LASER_APPROACH), "LaserApproach")
        focus_err, normal_err = 0.0, 0.0
        for si, s in enumerate(strokes):
            xs, ys = s[0]
            if si > 0:
                self.mv(a, rec, "R2_Mark", "L", L(xs, ys, config.LASER_LIFT), "S%02d_Above" % si)
            self.mv(a, rec, "R2_Mark", "L", L(xs, ys), "S%02d_Start" % si)
            # laser ON for this stroke
            self.set_laser(True)
            rec.do("R2_Mark", "LASER_ON", 1)
            self.r2.setSpeed(config.MARKING_SPEED)
            rec.speed("R2_Mark", config.MARKING_SPEED)
            prev = (xs, ys)
            for pi, (x, y) in enumerate(s[1:], start=1):
                self.mv(a, rec, "R2_Mark", "L", L(x, y), "S%02d_P%03d" % (si, pi))
                # trace: the segment just marked (thin dark strip on the surface)
                tris = cell.segment_tris(prev, (x, y), config.TRACE_WIDTH, config.TRACE_HEIGHT)
                self.RDK.AddShape(cell.tris_mat(tris), marking)
                prev = (x, y)
                # focus / orientation check at the real TCP
                T_P_tcp = invH(T_W_P) * a.tcp()
                focus_err = max(focus_err, abs(T_P_tcp.Pos()[2]))
                zt = [T_P_tcp[0, 2], T_P_tcp[1, 2], T_P_tcp[2, 2]]
                normal_err = max(normal_err, math.degrees(math.acos(max(-1.0, min(1.0, -zt[2])))))
            # laser OFF before any travel
            self.set_laser(False)
            rec.do("R2_Mark", "LASER_ON", 0)
            self.r2.setSpeed(config.TRAVEL_SPEED)
            rec.speed("R2_Mark", config.TRAVEL_SPEED)
            marking.setColor(list(config.TRACE_COLOR))
            self.mv(a, rec, "R2_Mark", "L", L(prev[0], prev[1], config.LASER_LIFT), "S%02d_Lift" % si)
        self.mv(a, rec, "R2_Mark", "L", L(prev[0], prev[1], config.LASER_APPROACH), "LaserRetract")
        self.mv(a, rec, "R2_Mark", "J", self._home_pose(a), "R2_Home", a.robot.JointsHome().list())
        rec.do("R2_Mark", "SIG_R2_CLEAR", 1)
        return focus_err, normal_err

    def _home_pose(self, a):
        return a.base_abs * a.robot.SolveFK(a.robot.JointsHome()) * a.T_F_T

    def r1_unload(self, plate, slot, rec):
        a = self.a1
        rec.new("R1_Unload", a, config.R1_LINEAR_SPEED)
        self.r1.setSpeed(config.R1_LINEAR_SPEED, config.R1_JOINT_SPEED, config.R1_LINEAR_ACCEL, config.R1_JOINT_ACCEL)
        rec.comment("R1_Unload", "WAIT SIG_R2_CLEAR = 1")
        G = cell.T_P_G()
        mark = plate.PoseAbs() * G
        place = slot.PoseAbs() * G
        self.mv(a, rec, "R1_Unload", "L", transl(0, 0, config.LIFT_HEIGHT) * mark, "MarkLeave")
        self.mv(a, rec, "R1_Unload", "J", transl(0, 0, config.LIFT_HEIGHT) * place, "PlaceApproach")
        self.mv(a, rec, "R1_Unload", "L", place, "Place")
        plate.setParentStatic(slot)                          # detach: plate now belongs to the outfeed slot
        rec.do("R1_Unload", "GRIPPER_CLOSE", 0)
        rec.comment("R1_Unload", "Detach %s to %s (open jaws)" % (plate.Name(), slot.Name()))
        self.log.event("R1", "detach", "%s released on %s" % (plate.Name(), slot.Name()))
        self.mv(a, rec, "R1_Unload", "L", place * transl(0, 0, -config.GRIP_APPROACH), "PlaceRetreat")
        self.mv(a, rec, "R1_Unload", "J", self._home_pose(a), "R1_Home", a.robot.JointsHome().list())

    def r2_outside_zone(self):
        p = self.a2.tcp().Pos()
        return not (config.SHARED_ZONE_X_MIN <= p[0] <= config.SHARED_ZONE_X_MAX), p

    # --- full cycle for one plate --------------------------------------------------
    def process(self, plate, out_index):
        name = plate.Name()
        res = {"plate": name}
        rgba = plate.Color()
        entry, dist = classify_color(rgba)
        res["color_read_rgba"] = [round(v, 3) for v in rgba]
        res["color_distance"] = round(dist, 3)
        if entry is None:
            msg = ("%s: colour %s does not match any defined colour (closest distance %.2f > tolerance %.2f). "
                   "Plate NOT marked, left on infeed." % (name, res["color_read_rgba"][:3], dist, config.COLOR_MATCH_TOLERANCE))
            self.log.event("VISION", "reject", msg)
            self.RDK.ShowMessage(msg, False)
            res["status"] = "REJECTED_UNKNOWN_COLOR"
            return res
        res["color_name"], res["text"] = entry["name"], entry["text"]
        self.log.event("VISION", "classify", "%s -> %s -> text '%s'" % (name, entry["name"], entry["text"]))
        strokes, info = text_path.text_to_plate_strokes(entry["text"])
        res["path"] = info
        self.RDK.setParam("CELL_STATE", "%s:LOAD" % name)
        self.signal("SIG_PLATE_READY", 0)
        self.signal("SIG_R2_CLEAR", 0)
        rec = ProgramRecorder(self.RDK, self.world, name)

        T_W_P = self.r1_load(plate, rec)
        self.signal("SIG_PLATE_READY", 1)

        self.RDK.setParam("CELL_STATE", "%s:MARK" % name)
        self.wait_signal("SIG_PLATE_READY", 1, "R2")
        if plate.Parent() != self.grip or self.r1.Busy():
            raise MotionError("Interlock: plate not held still by R1")
        focus_err, normal_err = self.r2_mark(plate, strokes, T_W_P, rec)
        outside, p = self.r2_outside_zone()
        if not outside:
            raise MotionError("Interlock: R2 TCP still inside shared zone at %s" % str(p))
        self.signal("SIG_R2_CLEAR", 1)

        self.RDK.setParam("CELL_STATE", "%s:UNLOAD" % name)
        self.wait_signal("SIG_R2_CLEAR", 1, "R1")
        slot = cell.item(self.RDK, "Outfeed_Slot_%d" % out_index, robolink.ITEM_TYPE_FRAME)
        self.r1_unload(plate, slot, rec)

        res["focus_error_max_mm"] = round(focus_err, 4)
        res["tool_axis_error_max_deg"] = round(normal_err, 4)
        # Program.Update() simulates the recorded programs on the robot models:
        # keep the view frozen until the robots are back in their real state
        self.RDK.Render(False)
        q1_now, q2_now = self.r1.Joints(), self.r2.Joints()
        try:
            res["programs"] = rec.estimate()
        finally:
            self.r1.setJoints(q1_now)
            self.r2.setJoints(q2_now)
            self.RDK.Render(True)
        res["cycle_time_estimate_s"] = round(sum(v["time_s"] for v in res["programs"].values()), 2)
        res["final_parent"] = plate.Parent().Name()
        res["status"] = "MARKED"
        return res


def main():
    RDK = robolink.Robolink()
    c = Cell(RDK)
    plates = [it for it in RDK.ItemList(robolink.ITEM_TYPE_OBJECT)
              if it.Name().startswith("Plate_") and it.Parent().Name().startswith("Infeed_Slot")]
    plates.sort(key=lambda p: p.Name())
    if not plates:
        RDK.setParam("CELL_STATE", "ERROR: no plates on the infeed")
        RDK.ShowMessage("No plates on the infeed. Run ResetCell first.", True)
        return
    results, out_index = [], 1
    t0 = time.time()
    try:
        for p in plates:
            r = c.process(p, out_index)
            if r["status"] == "MARKED":
                out_index += 1
            results.append(r)
        rejected = [r["plate"] for r in results if r["status"] != "MARKED"]
        if rejected:
            # cycle finished, but not every plate was marked (e.g. unknown colour)
            c.log.data["status"] = "OK_WITH_REJECTIONS"
            c.log.data["rejected_plates"] = rejected
            cell_state = "DONE_WITH_REJECTIONS: %s" % ", ".join(rejected)
        else:
            c.log.data["status"] = "OK"
            cell_state = "DONE"
    except Exception as e:
        c.set_laser(False)
        c.log.event("CELL", "error", str(e))
        c.log.data["status"] = "ERROR: %s" % e
        cell_state = "ERROR: %s" % e
        # set the state before the blocking message, so it is already visible
        RDK.setParam("CELL_STATE", cell_state)
        RDK.ShowMessage("Cycle stopped: %s" % e, True)
    # validation summary
    bad_laser = [m for m in c.move_laser_states if m[1] == "J" and m[2]]
    c.log.data.update({
        "results": results,
        "wall_time_s": round(time.time() - t0, 1),
        "laser_switches": c.laser_switches,
        "laser_on_during_joint_moves": len(bad_laser),
        "R1_min_joint_limit_margin_deg": round(c.a1.min_margin, 2),
        "R2_min_joint_limit_margin_deg": round(c.a2.min_margin, 2),
        "collisions_now": RDK.Collisions(),
        "simulation_speed": config.SIMULATION_SPEED,
    })
    path = c.log.save("run_cell_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
    c.log.save("run_cell_last.json")
    RDK.setParam("CELL_STATE", cell_state)
    print("Log:", path)


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        import traceback
        traceback.print_exc()
        # error outside the cycle (e.g. a station item missing at start-up):
        # make sure the station does not keep showing an old or "DONE" state
        try:
            robolink.Robolink().setParam("CELL_STATE", "ERROR: %s" % e)
        except Exception:
            pass
        raise
