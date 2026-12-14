"""
compare_results.py - Objective 8: compare the dynamic controller with the sequential baseline.

Reads results/dynamic_summary.json and results/sequential_summary.json (written by
run_dynamic.py / run_sequential.py) and writes results/comparison.md.
Standard library only, so it runs with RoboDK's embedded Python as well.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")


def load(name):
    with open(os.path.join(RES, "%s_summary.json" % name)) as f:
        return json.load(f)


def main():
    d, s = load("dynamic"), load("sequential")
    rows = [
        ("Parts finished", d["parts_finished"], s["parts_finished"], ""),
        ("Makespan [s]", d["makespan_s"], s["makespan_s"], "lower is better"),
        ("Cycle time per part [s]", d["cycle_time_per_part_s"], s["cycle_time_per_part_s"], "lower is better"),
        ("Robot utilization [%]", d["robot_utilization_pct"], s["robot_utilization_pct"], ""),
        ("CNC1 idle [s]", d["machine_idle_s"]["CNC1"], s["machine_idle_s"]["CNC1"], "lower is better"),
        ("CNC2 idle [s]", d["machine_idle_s"]["CNC2"], s["machine_idle_s"]["CNC2"], "lower is better"),
        ("CNC1 utilization [%]", d["machine_utilization_pct"]["CNC1"], s["machine_utilization_pct"]["CNC1"], ""),
        ("CNC2 utilization [%]", d["machine_utilization_pct"]["CNC2"], s["machine_utilization_pct"]["CNC2"], ""),
    ]
    out = ["# Dynamic (event-driven) vs. sequential controller", "",
           "| Metric | Dynamic | Sequential | Note |", "|---|---|---|---|"]
    for name, a, b, note in rows:
        out.append("| %s | %s | %s | %s |" % (name, a, b, note))
    gain = 100.0 * (s["makespan_s"] - d["makespan_s"]) / s["makespan_s"]
    out += ["", "Makespan reduction with the dynamic controller: **%.1f %%**" % gain]
    with open(os.path.join(RES, "comparison.md"), "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out))


if __name__ == "__main__":
    main()
