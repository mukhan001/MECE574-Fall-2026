# G5 – Vision-Guided Multi-Robot Bottling and Packaging Line

MECE 574 – Fall 2026 Term Project
Group G5: Elifnaz Uysal (21244410041), Elçin Bozkurt (22244410029)

A RoboDK simulation of a bottling and packaging line with three robots
(Fanuc LR Mate 200iD/4SH, UR10, Fanuc M-710iC/50), two cameras and a
Python "virtual PLC" that controls the whole cycle.

## Folder contents

| File / folder | Description |
|---|---|
| `BottlingLine.rdk` | RoboDK station (robots, cameras, conveyors and all programs) |
| `Python_Programs/` | Backup copies of all Python programs in the station |
| `*_Report.docx` / `*_Report.pdf` | Final technical report |
| `*.pptx` | Final presentation |
| Proposal | Project proposal |

## Requirements

- RoboDK (desktop) with its Python API
- Python 3 with these packages: `robodk`, `numpy`, `opencv-python`

  ```
  pip install robodk numpy opencv-python
  ```

## How to run

1. Open `BottlingLine.rdk` in RoboDK.
2. All Python programs are already inside the station tree.
   The files in `Python_Programs/` are only backups.
3. In the station tree, right-click **ANA_PLC** and choose **Run Python Script**.
4. ANA_PLC runs the full line automatically. In each cycle:
   - **LR_KutuAl** – the LR Mate places an empty box on the conveyor (random position).
   - **UR_GorusDoldur** – cameras find the box and the random bottles; the UR10 fills
     the box, and lying bottles go to the red reject bin.
   - **UR_KutuTasi** – the UR10 moves the full box (collision-checked path).
   - **M_Palet** – the M-710iC places the box on the randomly placed pallet.
5. The number of cycles is set by `CEVRIM` at the top of ANA_PLC (default: 5).
   At the end, a message shows the cycle times and statistics.

## Calibration

Camera calibration results are already saved inside the station.
Run **Kutu_Kalibrasyon** again only if the box camera is moved.

## Notes

- The red reject bin is assumed to be emptied by an operator.
- Known limitations and future work are explained in the final report.
