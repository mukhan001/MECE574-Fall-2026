"""Transfer moves between stations (shared by the RoboDK and the offline backend).

A MoveJ interpolates all six joints together. Between two far-apart stations the arm
can swing out on the way, e.g. the forearm towards the lathe front while the robot
turns from the infeed to the lathe. The planner tests the straight joint move against
the cell geometry (collision.py) and, only if it is not clear, inserts "tucked" via
points: the same joints with J2 pulled back. On the FANUC M-20iD the J3 axis is
coupled (the forearm angle is set by J3 alone), so moving only J2 pulls the wrist in
towards the robot without changing the tool orientation: held parts stay vertical.
If that is not enough, the route goes through home (last resort: the wrist is first
turned to its home angles where the robot stands).

A route is accepted when every configuration along it keeps PLAN_CLEARANCE from every
obstacle and the robot only enters a machine zone that one of the end points is in.
Routes are cached, so a 500-part study plans each transfer once.
"""
import config as C
import collision as CO


class PlanningError(RuntimeError):
    pass


def tuck(q, j2):
    out = list(q)
    out[1] = min(out[1], j2)
    return out


class Planner:
    def __init__(self, home=None, clearance=C.PLAN_CLEARANCE):
        self.home = list(home) if home is not None else None
        self.clearance = clearance
        self.cache = {}
        self.used = {"direct": 0, "via": 0}

    def _candidates(self, q0, q1):
        yield []
        for j2 in C.TUCK_J2:
            a, b = tuck(q0, j2), tuck(q1, j2)
            yield [a]
            yield [b]
            yield [a, b]
        if self.home is not None:
            j2 = C.TUCK_J2[-1]
            yield [tuck(q0, j2), self.home, tuck(q1, j2)]
            # last resort: wrist to its neutral (home) angles at the start, then go
            n0 = list(q0[:3]) + list(self.home[3:])
            yield [n0, self.home]
            for j2 in C.TUCK_J2:
                yield [n0, tuck(n0, j2), tuck(q1, j2)]

    def segment_ok(self, a, b, held, doors, allowed):
        if max(abs(x - y) for x, y in zip(a, b)) < 1e-6:
            return True, None
        ok, _, why = CO.path_check(CO.joint_path(a, b, C.PLAN_STEP_DEG), held, doors,
                                   self.clearance, allowed)
        return ok, why

    def route(self, q0, q1, held=(False, False), doors=(False, False)):
        """Via points (list of joint lists, possibly empty) for a MoveJ q0 -> q1."""
        key = (tuple(round(v, 3) for v in q0), tuple(round(v, 3) for v in q1),
               tuple(bool(h) for h in held), tuple(bool(d) for d in doors))
        if key in self.cache:
            return self.cache[key]
        allowed = CO.zones(q0, held) | CO.zones(q1, held)
        reasons, seen = [], set()
        for vias in self._candidates(q0, q1):
            sig = tuple(tuple(round(v, 3) for v in q) for q in vias)
            if sig in seen:
                continue
            seen.add(sig)
            pts = [list(q0)] + vias + [list(q1)]
            for a, b in zip(pts, pts[1:]):
                ok, why = self.segment_ok(a, b, held, doors, allowed)
                if not ok:
                    reasons.append(f"{len(vias)} via: {why}")
                    break
            else:
                self.cache[key] = vias
                self.used["via" if vias else "direct"] += 1
                return vias
        raise PlanningError("no clear transfer move from "
                            f"{[round(v) for v in q0]} to {[round(v) for v in q1]} "
                            f"(held {held}, doors {doors}): " + "; ".join(reasons))


_SHARED = {}


def shared_planner(home):
    """One planner (and cache) per process."""
    key = tuple(round(v, 3) for v in home)
    if key not in _SHARED:
        _SHARED[key] = Planner(home)
    return _SHARED[key]


# ------------------------------------------------------------------ every transfer of the program
def program_transfers(J):
    """All joint moves (from target, to target, held, doors) that the cell program
    (cell.py) can make, whatever the part sequence: used to verify the routes before
    a run (tests, self_test.py)."""
    n_grid = C.GRID_ROWS * C.GRID_COLS
    infeed = [f"infeed{k}_app_A" for k in range(n_grid)]
    outfeed = [f"outfeed{k}_app_A" for k in range(n_grid)]
    tray_a = [f"tray{s}_app_A" for s in range(C.TRAY_SLOTS)]
    tray_b = [f"tray{s}_app_B" for s in range(C.TRAY_SLOTS)]
    closed = (False, False)
    out = []

    def add(froms, tos, held, doors=closed):
        for a in froms:
            for b in tos:
                if a != b:
                    out.append((a, b, held, doors))

    free = (False, False)
    pick_next = infeed + tray_a                     # next part for the lathe (gripper A)
    drain = ["lathe_out_B", "vmc_out_A", "home"]    # nothing left to pick
    # start
    add(["home"], infeed[:1], free)
    # a part in A goes to the lathe (lathe_out_B: unload first, lathe_out_A: empty lathe)
    add(infeed + tray_a, ["lathe_out_A", "lathe_out_B"], (True, False))
    # lathe swap inside the machine: J6 +-180 (door open)
    out.append(("lathe_in_B", "lathe_in_A", (True, True), (True, False)))
    # after the lathe: B holds the turned part -> inspection (S2/S3) or straight to the VMC (S1)
    add(["lathe_out_A", "lathe_out_B"], ["insp_app_B", "vmc_out_A", "vmc_out_B"], (False, True))
    # after the lathe without unloading (first part): next pick
    add(["lathe_out_A"], pick_next + drain, free)
    # after the inspection
    add(["insp_lift_B"], ["vmc_out_A", "vmc_out_B", "reject_app_B"] + tray_b, (False, True))
    # VMC swap inside the machine (door open)
    out.append(("vmc_above_A", "vmc_above_B", (True, True), (False, True)))
    # after the VMC: A holds the finished part -> outfeed; or nothing held -> next pick / drain
    add(["vmc_out_A", "vmc_out_B"], outfeed, (True, False))
    add(["vmc_out_B"], pick_next + drain, free)
    # after placing a part: next pick, or drain the machines, or home
    add(outfeed + tray_b + ["reject_app_B"], pick_next + drain, free)
    # J must contain every name used above
    missing = {n for a, b, _, _ in out for n in (a, b) if n not in J}
    if missing:
        raise KeyError(f"program_transfers: unknown targets {sorted(missing)}")
    return out


def check_transfers(J, planner=None):
    """Plan every program transfer. Returns (n checked, n with via points, failures)."""
    planner = planner or shared_planner(J["home"])
    fails, n_via = [], 0
    trs = program_transfers(J)
    for a, b, held, doors in trs:
        try:
            vias = planner.route(J[a], J[b], held, doors)
            n_via += bool(vias)
        except PlanningError as e:
            fails.append((a, b, held, str(e).split(": ", 1)[-1][:160]))
    return len(trs), n_via, fails
