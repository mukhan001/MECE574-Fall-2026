# G06 – Dual-Robot Clinical Laboratory Cell

MECE 574 – Fall 2026 Term Project, Group G06 (RoboDK + Python API): Ömer Anıl Dilek (22244410036), Nehir Erdal (22244410035)

Two UR10e collaborative robots prepare blood sample tubes: R1 localizes a randomly placed rack with a camera, scans each tube and loads two 8-position centrifuges in balance; R2 delivers the spun tubes to the analyzer or the urgent (STAT) rack. An event-driven virtual PLC written in Python decides every robot action from the current state of the cell, handles faults (unreadable barcode, low volume, missed grasp, centrifuge failure) and gives STAT samples priority.

## Contents

| # | Item | File |
|---|------|------|
| 1 | Proposal | [1_Proposal/G06_Project_Proposal.pdf](1_Proposal/G06_Project_Proposal.pdf) – revised and approved proposal |
| 2 | Project files (rdk, py) | [2_Project_Files/](2_Project_Files/) – station `MECE574_Lab_Cell.rdk`, Python code, STL geometry |
| 3 | Presentation | [3_Presentation/G06_Presentation.pptx](3_Presentation/G06_Presentation.pptx) (the last slide embeds the demo video) |
| 4 | Final report | [4_Final_Report/G06_Final_Report.pdf](4_Final_Report/G06_Final_Report.pdf) and [.docx](4_Final_Report/G06_Final_Report.docx) |
| 5 | Demo video | [5_Demo_Video/G06_Demo_Video.mp4](5_Demo_Video/G06_Demo_Video.mp4) (RoboDK, scenario S3 with faults, 8× speed, 1:36) |

## How to run

Requirements: RoboDK 6.x. For running from a terminal also Python 3 with `numpy` and the `robodk` package that ships with RoboDK.

1. Download the whole `2_Project_Files` folder and keep all its files together (the `.rdk` file finds the code next to it).
2. Open `2_Project_Files/MECE574_Lab_Cell.rdk` in RoboDK (File > Open).
3. In the station tree, double-click **Run S3 with faults (demo)** (or right-click > Run).
   Tubes arrive at random times, R1 localizes the rack, scans the tubes and loads balanced batches into the centrifuges, R2 delivers them. The status bar shows the time, the delivered tubes and the events.

Other programs in the station tree: `Run S1 sequential`, `Run S2 event-driven`, `Run S3 STAT priority`, `Run S3 without wrist camera`. A new run removes the tubes of the previous one.

### From a terminal (optional)

Inside `2_Project_Files`, with RoboDK open and `PYTHONPATH` pointing to RoboDK's Python folder (e.g. `<RoboDK>/Python` on Windows, `RoboDK.app/Contents/Python` on macOS):

```
python3 lab_sim.py 40       # statistics of all scenarios over 40 random runs (RoboDK not needed)
python3 play.py S3F 1 8     # rebuild the station and play a scenario: scenario, seed, speed
./verify_final.sh           # collision verification in RoboDK (1-2 hours)
```

Scenarios: `S1` sequential, `S2` event-driven, `S3` event-driven + STAT priority, `S1F` `S2F` `S3F` the same with centrifuge failures, `S3_nocorr` S3 without the wrist-camera correction.

## Main files in 2_Project_Files

| File | Content |
|------|---------|
| `MECE574_Lab_Cell.rdk` | RoboDK station with the complete cell and the "Run ..." programs |
| `lab_sim.py` | virtual PLC: state machines, scheduling, STAT priority, centrifuge balancing, faults |
| `run_in_station.py` | plays a scenario in the open station (started by the "Run ..." programs) |
| `play.py` | rebuilds the station and plays a scenario with moving tubes |
| `lab_station.py`, `scene.py`, `env.py` | station builder and parametric geometry |
| `verify.py`, `verify_final.sh`, `verify_final.log` | collision verification and its result |
| `robot_select.py`, `robot_selection.json` | robot comparison (UR10e selected) |
| `results_final.json` | results used in the report and presentation |

## Key results (40 random runs × 24 samples)

- Concurrent event-driven control (S2) cuts the completion time from 721 s to 546 s (−24 %).
- STAT priority (S3) cuts the mean STAT turnaround from 421 s to 174 s (−59 %), at +5 % for routine samples.
- Optimized centrifuge loading keeps the mean rotor imbalance at 0.55 g (limit 3 g).
- The wrist-camera correction reduces missed grasps from 36 % to 2.6 %.
- No collisions in 516 target poses and 32 611 time samples checked in RoboDK.
