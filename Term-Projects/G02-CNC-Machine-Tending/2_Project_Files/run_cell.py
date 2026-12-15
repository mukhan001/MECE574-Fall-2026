"""Run the machine tending cell in one scenario.

    python run_cell.py --scenario 3 --parts 3 --demo --speed 2   RoboDK (RoboDK must be open,
                                                                 station built by build_station.py)
    python run_cell.py --scenario 3 --parts 3 --demo --offline   same program, offline model
    python run_cell.py --all --parts 4 --demo                    scenarios 1, 2 and 3 in a row
    python run_cell.py --reset --parts 3                         RoboDK: parts back on the
                                                                 infeed, robot home

In RoboDK the same runs start from the station programs "Scenario 1/2/3", "Stop" and
"Reset cell" (station_ctl.py). Ctrl+C, SIGTERM or the "Stop" program stop a RoboDK run at
the next PLC scan: the robot stops, the cell stays as it is, no result file is written.

Scenarios: 1 = no inspection, 2 = inspection + reject, 3 = inspection + automated rework.
--demo fixes the diameters of parts 1-4 so the video shows every path (config.DEMO_FORCED):
part 1 good, part 2 oversize -> rework -> good, part 3 oversize -> rework still oversize ->
scrap, part 4 undersize -> scrap (--parts 3: the first three only). Without --demo all
diameters come from the random process model.

Every run is saved to results/runs/<backend>_S<scenario>_<parts>p_seed<seed>[_demo].json
(KPIs, every part with its readings, the event log and the state timelines).
"""
import argparse
import json
import os
import signal
import time

import config as C
import station_ctl
from cell import Cell
from station_ctl import SCENARIO_NAMES

KPI_ROWS = [("makespan_s", "makespan (s)"), ("time_per_part_s", "time per part (s)"),
            ("cycle_time_s", "cycle time between shipped (s)"),
            ("good_per_hour", "good parts / h"), ("shipped", "shipped"),
            ("good_shipped", "good shipped"), ("defective_shipped", "defective shipped"),
            ("rejected", "rejected (scrap)"), ("reworked", "reworked"),
            ("rework_saved", "saved by rework"), ("scrap_rate", "scrap rate"),
            ("inspect_s_per_part", "inspection time / part (s)"),
            ("lathe_util", "lathe utilisation"), ("lathe_wait_robot", "lathe waiting for robot"),
            ("lathe_idle", "lathe idle (empty)"),
            ("vmc_util", "VMC utilisation"), ("vmc_wait_robot", "VMC waiting for robot"),
            ("vmc_idle", "VMC idle (empty)")]

PERCENT = {"scrap_rate", "lathe_util", "vmc_util", "lathe_wait_robot", "lathe_idle", "vmc_wait_robot", "vmc_idle"}


def make_backend(offline, speed):
    if offline:
        from sim_offline import OfflineBackend
        return OfflineBackend()
    from cell_robodk import RoboDKBackend
    return RoboDKBackend(sim_speed=speed)


def run_name(backend_name, scenario, parts, seed, demo, tag=""):
    return (f"{backend_name}_S{scenario}_{parts}p_seed{seed}{'_demo' if demo else ''}"
            f"{'_' + tag if tag else ''}.json")


def run_one(backend, scenario, parts, seed, demo, verbose=True, tag=""):
    cell = Cell(backend, scenario, parts, seed=seed, demo=demo, verbose=verbose)
    t0 = time.time()
    res = cell.run()
    res["wall_time_s"] = round(time.time() - t0, 1)
    os.makedirs(C.RUNS, exist_ok=True)
    path = os.path.join(C.RUNS, run_name(backend.name, scenario, parts, seed, demo, tag))
    with open(path, "w") as f:
        json.dump(res, f, indent=1)
    return res, path


def table(results):
    head = f"{'KPI':31s}" + "".join(f"{'S' + str(r['scenario']):>10s}" for r in results)
    lines = [head, "-" * len(head)]
    for key, label in KPI_ROWS:
        row = f"{label:31s}"
        for r in results:
            v = r["kpis"][key]
            if v is None:
                row += f"{'-':>10s}"
            elif key in PERCENT:
                row += f"{100 * v:>9.1f}%"
            elif isinstance(v, float):
                row += f"{v:>10.1f}"
            else:
                row += f"{v:>10d}"
        lines.append(row)
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description="Run the CNC machine tending cell")
    ap.add_argument("--scenario", type=int, choices=(1, 2, 3), default=3)
    ap.add_argument("--all", action="store_true", help="run scenarios 1, 2 and 3")
    ap.add_argument("--parts", type=int, default=8,
                    help="number of parts (demo: 3 = good / rework ok / rework fails, 4 adds undersize)")
    ap.add_argument("--seed", type=int, default=C.DEFAULT_SEED)
    ap.add_argument("--demo", action="store_true", help="fixed demo parts: 1 good, 2 rework ok, 3 rework fails, 4 undersize")
    ap.add_argument("--offline", action="store_true", help="offline model instead of RoboDK")
    ap.add_argument("--speed", type=float, default=C.SIM_SPEED, help="RoboDK simulation speed")
    ap.add_argument("--tag", default="", help="suffix for the result file name")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--reset", action="store_true",
                    help="RoboDK: only reset the cell (parts on the infeed, robot home)")
    ap.add_argument("--station", action="store_true",
                    help="started by a station program: errors are shown in RoboDK")
    ap.add_argument("--popup", action="store_true", help="RoboDK: show the result in a popup")
    a = ap.parse_args()
    if a.reset and a.offline:
        ap.error("--reset is for the RoboDK cell")
    if not a.offline and a.parts > C.MAX_PARTS_ROBODK:
        ap.error(f"the RoboDK infeed holds {C.MAX_PARTS_ROBODK} parts (use --offline for more)")

    if a.offline:
        results = []
        for s in scenarios(a):                    # fresh clock / report per scenario
            results.append(run_and_report(make_backend(True, a.speed), s, a))
        print()
        print(table(results))
    else:
        run_robodk(a)


def scenarios(a):
    return (1, 2, 3) if a.all else (a.scenario,)


def run_and_report(backend, s, a):
    res, path = run_one(backend, s, a.parts, a.seed, a.demo, verbose=not a.quiet, tag=a.tag)
    print(f"saved {path}")
    rep = res["backend_report"]
    print("backend:", ", ".join(f"{k}={v}" for k, v in rep.items() if not isinstance(v, (list, dict))))
    return res


def summary(res, a):
    """Popup text after a RoboDK run: this run, then the last RoboDK run of every scenario
    with the same parts (results/runs), so the difference between the scenarios shows."""
    # short lines: RoboDK's popup wraps at about 40 characters
    k, s = res["kpis"], res["scenario"]
    lines = [f"Scenario {s} - {SCENARIO_NAMES[s]}",
             f"{a.parts}{' demo' if a.demo else ''} parts finished in {k['makespan_s']:.0f} s", "",
             f"Shipped {k['shipped']}: {k['good_shipped']} good, {k['defective_shipped']} defective",
             f"Scrapped {k['rejected']}, reworked {k['reworked']} ({k['rework_saved']} saved)"]
    runs = []
    for o in (1, 2, 3):
        path = os.path.join(C.RUNS, run_name("robodk", o, a.parts, a.seed, a.demo, a.tag))
        if os.path.isfile(path):
            with open(path) as f:
                runs.append(json.load(f))
    if len(runs) > 1:
        lines += ["", "Last RoboDK run with these parts:"]
        for r in runs:
            q = r["kpis"]
            lines.append(f"S{r['scenario']}: shipped {q['shipped']}, defective "
                         f"{q['defective_shipped']}, scrap {q['rejected']}")
        lines.append("Time: " + ", ".join(f"S{r['scenario']} {r['kpis']['makespan_s']:.0f} s"
                                          for r in runs))
    return "\n".join(lines)


def run_robodk(a):
    """RoboDK run(s) that the operator can stop at any time (SIGINT / SIGTERM)."""
    from cell_robodk import OperatorStop

    state = {"stop": False, "backend": None}

    def on_signal(signum, frame):
        if state["stop"]:                         # second request: quit at once
            raise KeyboardInterrupt
        state["stop"] = True
        print(f"\nstop requested ({signal.Signals(signum).name})", flush=True)
        if state["backend"] is not None:
            state["backend"].stop_requested = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    me = os.getpid()
    if station_ctl.WINDOWS:
        # Windows cannot send SIGTERM: the "Stop" program writes results/.cell_stop instead
        import threading

        def watch_stop_file():
            while not state["stop"]:
                if station_ctl.stop_requested(C.HERE, me):
                    state["stop"] = True
                    print("\nstop requested (Stop program)", flush=True)
                    if state["backend"] is not None:
                        state["backend"].stop_requested = True
                    return
                time.sleep(0.2)

        threading.Thread(target=watch_stop_file, daemon=True).start()
    station_ctl.write_running(C.HERE, me, "reset" if a.reset else
                              "+".join(f"S{s}" for s in scenarios(a)))
    backend, current, results = None, None, []
    try:
        backend = make_backend(False, a.speed)
        state["backend"] = backend
        backend.stop_requested = state["stop"]
        if a.reset:
            backend.reset([None] * a.parts)
            backend.message(f"Cell reset: {a.parts} parts on the infeed, robot home - "
                            f"double click a scenario to start")
            print("cell reset")
            return
        for s in scenarios(a):
            current = s
            if state["stop"]:
                raise OperatorStop("stopped by the operator")
            results.append(run_and_report(backend, s, a))
        print()
        print(table(results))
        station_ctl.clear_running(C.HERE, me)     # finished: a new start need not wait
        if a.popup:
            backend.RDK.ShowMessage(summary(results[-1], a), True)
    except OperatorStop:
        msg = (f"Scenario {current} stopped by the operator - double click a scenario to "
               f"start again, or Reset cell" if current else "stopped by the operator")
        print(msg)
        backend.halt(msg)
    except Exception as e:
        if a.station and backend is not None:     # no console in a station run: show it
            try:
                backend.robot.Stop()
                backend.RDK.ShowMessage(f"Cell program error: {e}\n\n"
                                        f"Details: {station_ctl.LOG_FILE}", True)
            except Exception:
                pass
        raise
    finally:
        station_ctl.clear_running(C.HERE, me)


if __name__ == "__main__":
    main()
