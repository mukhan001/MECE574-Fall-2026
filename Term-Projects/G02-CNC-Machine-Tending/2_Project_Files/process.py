"""Process and quality model: parts, the simulated OP10 diameter error and the laser
micrometer.

Fair comparison of the scenarios: every random number of a part comes from its own
generator seeded with (run seed, part id). Part 7 therefore has exactly the same
diameter error, gauge noise and rework result in scenario 1, 2 and 3, whatever
happened to the other parts.
"""
import math
import random

import config as C

GOOD, REWORK, SCRAP = "GOOD", "REWORK", "SCRAP"
LIMIT_EPS = 1e-9     # mm: the limits themselves (47.980 / 48.020) are good, as in the proposal table


def within_tol(dev):
    return abs(dev) <= C.TOL + LIMIT_EPS


class Part:
    def __init__(self, pid, seed, demo=False):
        self.id = pid
        self.name = f"Part {pid:02d}"
        rng = random.Random(f"{seed}-part-{pid}")
        self.dev_first = rng.gauss(C.DEV_MEAN, C.DEV_SIGMA)          # after OP10
        self.dev_rework = rng.gauss(0.0, C.REWORK_SIGMA)             # after the correction pass
        self.ovality_phase = rng.uniform(0.0, 180.0)
        self._noise = [rng.gauss(0.0, C.GAUGE_NOISE) for _ in range(12)]
        if demo and pid in C.DEMO_FORCED:
            self.dev_first = C.DEMO_FORCED[pid]
            self.dev_rework = C.DEMO_REWORK_RESULT.get(pid, self.dev_rework)
        self.passes = 0              # completed lathe passes (1 = first pass, 2 = after rework)
        self.rework_count = 0
        self.ops = []                # completed operations: "OP10", "OP10-RW", "OP20"
        self.measurements = []       # [{"t", "readings", "mean", "decision", "after_rework", "reason"}]
        self.state = "raw"           # raw / turned / rework / finished / scrap (colour in RoboDK)
        self.location = "infeed"
        self.destination = None      # outfeed / reject
        self.correction = None       # X offset (mm) sent with the rework program
        self.t_in = None             # time it left the infeed
        self.t_out = None            # time it reached the outfeed or the reject bin

    # ---------------------------------------------------------------- truth
    @property
    def true_dev(self):
        """Real diameter error now (mm); None before the first lathe pass."""
        if self.passes == 0:
            return None
        return self.dev_first if self.passes == 1 else self.dev_rework

    @property
    def true_diameter(self):
        d = self.true_dev
        return None if d is None else C.NOMINAL_D + d

    @property
    def in_tolerance(self):
        d = self.true_dev
        return d is not None and within_tol(d)

    # ---------------------------------------------------------------- gauge
    def read_gauge(self, angle_deg, k):
        """One laser micrometer reading at a rotation angle: true diameter + 2-lobe
        ovality + gauge noise. The ovality cancels in the mean of 0/60/120 deg."""
        ov = C.OVALITY * math.cos(math.radians(2.0 * (angle_deg + self.ovality_phase)))
        noise = self._noise[(self.passes - 1) * 6 + k % 6]
        return C.NOMINAL_D + self.true_dev + ov + noise

    def to_dict(self):
        return dict(id=self.id, dev_first=round(self.dev_first, 5),
                    dev_rework=round(self.dev_rework, 5) if self.rework_count else None,
                    final_dev=None if self.true_dev is None else round(self.true_dev, 5),
                    in_tolerance=self.in_tolerance, rework_count=self.rework_count,
                    ops=self.ops, destination=self.destination, state=self.state,
                    correction=self.correction,
                    measurements=self.measurements,
                    t_in=None if self.t_in is None else round(self.t_in, 2),
                    t_out=None if self.t_out is None else round(self.t_out, 2))


def classify(mean_d, part, scenario):
    """PLC decision for a measured diameter (mm). Returns (decision, destination)."""
    dev = mean_d - C.NOMINAL_D
    if within_tol(dev):
        return GOOD, "vmc"
    if dev > 0 and scenario == 3 and part.rework_count < C.MAX_REWORK:
        return REWORK, "tray"
    return SCRAP, "reject"       # undersize, failed rework, or (scenario 2) any defect


def reason(mean_d, part, scenario, decision):
    """Why the PLC decided this, in words (for the log, RoboDK status bar and the video).
    Call it before the decision changes the part (rework count)."""
    dev = mean_d - C.NOMINAL_D
    after = " after rework" if part.rework_count else ""
    if decision == GOOD:
        return f"in tolerance{after} ({dev:+.4f} mm)"
    if decision == REWORK:
        return f"oversize {dev:+.4f} mm, correction pass with X offset {-dev:+.4f} mm"
    if dev < 0:
        return f"undersize {dev:+.4f} mm{after}, material is gone"
    if part.rework_count >= C.MAX_REWORK:
        return f"still oversize {dev:+.4f} mm after rework, limit is {C.MAX_REWORK} rework"
    return f"oversize {dev:+.4f} mm, no rework in scenario {scenario}"


def expected_rates():
    """Analytic first-pass rates of the assumed process (for the report / sanity checks)."""
    def phi(x):
        return 0.5 * (1 + math.erf(x / math.sqrt(2)))
    hi = (C.TOL - C.DEV_MEAN) / C.DEV_SIGMA
    lo = (-C.TOL - C.DEV_MEAN) / C.DEV_SIGMA
    good = phi(hi) - phi(lo)
    rework = 1 - phi(hi)
    scrap = phi(lo)
    rw_good = phi(C.TOL / C.REWORK_SIGMA) - phi(-C.TOL / C.REWORK_SIGMA)
    return dict(good=good, rework=rework, scrap=scrap, rework_success=rw_good)
