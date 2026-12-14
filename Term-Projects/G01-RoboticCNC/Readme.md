# G01 – Robotic CNC Machine Tending Cell

MECE 574 – Fall 2026 Term Project
Group G01: Berşan Murat Canlı (22244410040), Halilibrahim Özkan (23244410020)

A RoboDK simulation of a machine tending cell: one ABB CRB 1300-7/1.4 robot serves
two CNC machines with sliding doors (one-axis mechanisms), an input and an output
pallet, and a safety column between the machines. The cell is controlled through the
RoboDK Python API by events: each CNC machine runs in its own thread with its own
finite state machine, a scheduler decides which machine to serve next, and a motion
planner finds the fastest collision-free path around the column.

## Folder contents

| Folder | Contents |
|---|---|
| `1_Proposal/` | `G01_Project_Proposal.pdf` – revised and approved project proposal |
| `2_Project_Files/` | `MECE574_CNC_Tending_Cell.rdk` (RoboDK station with the complete cell and all programs), the Python programs (`*.py`) and `results/` (results of the runs used in the report and the presentation) |
| `3_Presentation/` | `G01_Presentation.pptx` – final presentation |
| `4_Final_Report/` | `G01_Final_Report.docx` and `G01_Final_Report.pdf` – final report |
| Demonstration video | Not included |

Python programs in `2_Project_Files/`:

| Program | What it does |
|---|---|
| `main_program.py` | **MAIN PROGRAM**: runs the event-driven controller, then the sequential (fixed-order) controller on the same job, and shows a comparison |
| `run_dynamic.py` / `run_sequential.py` | Runs one controller only |
| `verify_cell.py` | Checks reachability, joint limits, singularities and collisions |
| `reset_cell.py` | Puts the parts back on the input pallet, opens the doors, sends the robot home |
| `build_station.py` | Builds the whole cell from scratch and saves the station |
| `cell_controller.py` | Machine threads, event queue, scheduler and robot state machine |
| `planner.py` | Obstacle-aware motion planner |
| `config.py`, `layout.py`, `geometry.py`, `collisions.py`, `rdk_compat.py` | Cell dimensions and support modules |
| `compare_results.py` | Writes `results/comparison.md` |

## Requirements

- RoboDK (desktop) with its Python API
- Python 3 with the `robodk` package (standard library otherwise)

  ```
  pip install robodk
  ```

## How to run

1. Download the `2_Project_Files` folder and keep all its files **together in one folder**.
   The programs find the project folder through the open station.
2. Open `MECE574_CNC_Tending_Cell.rdk` in RoboDK.
3. In the station tree, double-click **MAIN PROGRAM** (or right-click it and choose
   **Run Python Script**).
4. The robot processes all 8 parts with the event-driven controller, the cell is reset,
   and the same job runs with the sequential controller. Both runs stop by themselves.
   At the end, a message compares the makespan, robot utilization and machine idle times.
5. Optional programs in the station tree:
   - **verify_cell** – verification of all poses, approach moves and transfers
     (writes `results/verification.txt`)
   - **run_dynamic** / **run_sequential** – one controller only
   - **reset_cell** – back to the start state

All results (summary, event and part files, comparison, logs) are written to the
`results` folder next to the station. `SIM_SPEED` in `config.py` sets the simulation
speed; results are given in simulated seconds, so a faster setting only shortens the run.

## Results (8 parts, same job)

| | Event-driven | Sequential |
|---|---|---|
| Makespan | 335.9 s | 364.8 s (event-driven 7.9 % shorter) |
| CNC 1 idle time | 104.6 s | 161.8 s |
| Robot utilization | 40.7 % | 37.8 % |

Verification: 54/54 poses reachable, 0 poses near joint limits or singularities,
36/36 approach/retreat moves and 12/12 transfers collision-free (8 transfers use
via points around the column).

## Notes

- The gripper is a simplified model with Robotiq 2F-85 dimensions; its fingers do not move.
- The part held in the gripper is not collision-checked.
- Limitations and future work are explained in the final report.
