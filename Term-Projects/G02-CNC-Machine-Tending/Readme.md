# G02 – Robotic CNC Machine Tending Cell with In-Line Inspection and Automated Rework

MECE 574 – Fall 2026 Term Project
Group G02: Ömer Ersoy, Arda Giresunlu

A RoboDK simulation of a machine tending cell: one FANUC M-20iD/25 robot with a dual
gripper serves a CNC lathe (OP10) and a machining centre (OP20). After turning, every part
is measured with a laser micrometer and classified as good, rework or scrap; rework parts
go back to the lathe automatically. A Python program (RoboDK API) works as a virtual PLC
with machine states, door interlocks, a safety monitor and part tracking.

The cell is compared in three scenarios on the same parts:

| Scenario | Rule |
|---|---|
| 1 – No inspection | Every part is shipped, bad ones too |
| 2 – Inspection and rejection | Out-of-tolerance parts go to the reject bin |
| 3 – Inspection and automated rework | Oversize parts get a second lathe pass (once) |

## Folder contents

| Folder | Contents |
|---|---|
| `1_Proposal/` | `G02_Project_Proposal.pdf` – approved project proposal |
| `2_Project_Files/` | `CNC Machine Tending Cell.rdk` (RoboDK station with the cell and the station programs), the Python programs (`*.py`) and `results/runs/` (data of the runs used in the report) |
| `3_Presentation/` | `G02_Presentation.pptx` – final presentation (scenario videos embedded) |
| `4_Final_Report/` | `G02_Final_Report.docx` and `G02_Final_Report.pdf` – final report |
| `5_Demonstration_Video/` | RoboDK recordings of scenarios 1, 2 and 3 |

Python programs in `2_Project_Files/`:

| Program | What it does |
|---|---|
| `run_cell.py` | **MAIN PROGRAM**: runs one or all scenarios and prints the results |
| `station_ctl.py` | Launcher behind the station buttons in RoboDK (Scenario 1/2/3, Stop, Reset cell) |
| `cell.py` | Robot task sequence for the three scenarios |
| `plc.py` | Virtual PLC: machine states, door interlocks, safety monitor, part tracking, results |
| `process.py` | Simulated diameter errors and the good / rework / scrap decision |
| `cell_robodk.py` | RoboDK connection: moves, doors, gripper attach/detach, laser beam sensor |
| `sim_offline.py`, `kin.py`, `collision.py`, `paths.py` | Offline model (no RoboDK needed), collision checks, path planning |
| `config.py`, `layout.py`, `targets.py` | Cell dimensions, robot targets and all parameters |

## Requirements

- RoboDK (desktop) with a licence that allows the Python API
- Python 3 with `numpy` and `robodk`. RoboDK's own Python already has both, so normally
  nothing has to be installed. On Windows, if no suitable Python is found, run
  `setup_windows.bat` once.

## How to run

### In RoboDK (recommended)

1. Keep all files of `2_Project_Files/` together in one folder.
2. Double-click `CNC Machine Tending Cell.rdk` **inside that folder** to open it in RoboDK
   (the station buttons look for the Python files next to the station file).
3. In the station tree on the left, double-click:
   - `Reset cell` – parts back on the infeed, robot home
   - `Scenario 1 - no inspection`, `Scenario 2 - inspection + scrap` or
     `Scenario 3 - inspection + rework` – runs the scenario with 3 demo parts
     (part 1 good, part 2 oversize → reworked → good, part 3 oversize → rework fails → scrap)
   - `Stop` – stops a running scenario

   Progress is shown in the RoboDK status bar and a summary window opens at the end.
   The run log is written to `results/station_run.log`.

### From the command line

Open a terminal in `2_Project_Files/`:

```
python run_cell.py --scenario 3 --demo --parts 3     # one scenario in RoboDK (RoboDK must be open)
python run_cell.py --offline --all --parts 100       # all scenarios, 100 parts, without RoboDK
```

Each run is saved as a JSON file in `results/runs/`.

## Results (100 parts, same parts in every scenario)

| | Scenario 1 | Scenario 2 | Scenario 3 |
|---|---|---|---|
| Good parts shipped | 97 | 96 | 100 |
| Bad parts shipped | 3 | 0 | 0 |
| Scrapped | 0 | 4 | 0 |
| Total time | 100.5 min | 100.6 min | 103.8 min |
| Good parts per hour | 57.9 | 57.3 | 57.8 |

Measuring every part costs almost no time because the robot measures while the lathe is
cutting the next part; rework gives zero defects for about 3 % more time.
