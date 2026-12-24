# G09 — Automated 3D Robotic Spray Painting

MECE574 Industrial Automation and Robotics Technology — Fall 2026–2027  
Atılım University, Department of Mechatronics Engineering

**Group G9:** Alaa Wael Taha Elsayed Mohamed Nadr and Zoha Rizwan Rahiman

## Project overview

The RoboDK workcell uses a UR10 robot, a spray gun, and a KUKA KP1-V 500 rotary positioner to paint a curved automotive-style mirror housing. Surface-based trajectories are generated from the 3D mesh and executed using two strategies: indexed painting (the rotary axis is stationary during spraying) and synchronized painting (the robot and rotary axis move together). Native RoboDK spray particles provide visible simulated deposition on the housing.

## How to run

### Requirements

- RoboDK with Python support and its Python API.
- Python 3, if running the standalone replay script.

### Recommended: Run inside RoboDK

1. Download the entire **G09-Robotic-Spray-Painting** folder, preserving its directory structure. Do not download only the station file.
2. Open [Technical/G9_3D_Spray_Painting_FINAL_SUBMISSION.rdk](Technical/G9_3D_Spray_Painting_FINAL_SUBMISSION.rdk) in RoboDK.
3. Double-click **Painting_Demo** in the station tree.
4. Enter the desired option when prompted:
   - **1** — Synchronized painting.
   - **2** — Indexed painting.
   - **3** — Reset the workcell and clear the spray particles.
5. Observe the robot following the saved trajectories and depositing yellow spray particles on the housing. The robot returns to home when painting is completed.

The two cycle JSON files must remain next to the station in the `Technical` folder. The demonstration replays the saved, verified cycles; it does not recalculate inverse kinematics.

### Alternative: Standalone replay

Open the station in RoboDK first. From a terminal in the `Technical` directory, install the RoboDK Python API if needed:

```bash
python -m pip install robodk
```

Run the selected simulation:

```bash
python Painting_Demo.py --strategy synchronized --speed 5
python Painting_Demo.py --strategy indexed --speed 5
```

Use `--strategy both` to run the two strategies sequentially. Speed 5 is the setting used for the recorded native particle statistics; faster visual playback can change particle density.

## Results

| Metric | Indexed | Synchronized |
|---|---:|---:|
| Completed painting passes | 32/32 | 32/32 |
| Painting waypoints | 608 | 608 |
| Painting segments | 576 | 576 |
| Native particle target hits | 96.5848% | 96.5773% |
| Estimated geometric coverage | 100% | 100% |
| Estimated cycle time | 224.60 s | 204.69 s |
| Current collisions at end of recorded playback | 0 | 0 |

The collision checks used 65 active collision pairs. Coverage is a geometric estimate, not measured coating thickness. Cycle time is a joint-speed-model estimate rather than measured hardware runtime.

![Native painting simulation](Technical/G9_Final_Native_Painting.png)

## Project files

- [Proposal](Proposal/MECE574_G9_Revised_3D_Spray_Painting_Proposal.pdf) — original revised project proposal.
- [Technical](Technical/) — RoboDK station, Python trajectory and replay programs, mesh geometry, saved plan and cycle data, evaluation results, figures, and development evidence.
- [Final report (PDF)](Report/G9_Final_Report.pdf) and [Word version](Report/G9_Final_Report.docx).
- [Final presentation](Presentation/G9_Final_Presentation.pptx).
- [Submission manifest](SUBMISSION_MANIFEST.json) — file checksums.

The project can be demonstrated live using the RoboDK station; no separate demonstration video is required for playback. The development scripts are retained for reference and are not needed to run the final demonstration.
