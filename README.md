# Adaptive Multi-Robot Arc Welding Workcell — MECE 574 (Group G14)

**Student:** Deniz Yüksel (`23244410008`) — Group G14  
**Course:** MECE 574 — Industrial Automation and Robotics Technology (Fall 2026)  
**Department:** Mechatronics Engineering, Atılım University  

<p align="center">
  <img src="media/workcell_hero_3d.png" alt="Adaptive Multi-Robot Arc Welding Workcell in RoboDK" width="85%">
</p>

## Overview
Fully automated, collision-free multi-robot arc welding workcell in **RoboDK** combining native GUI Targets/Programs with 8 embedded Python API scripts:
- **Random Plate Offsets:** Randomized positional (`Δx, Δy`) and angular (`Δθz`) perturbations applied to `550 × 400 mm` plates every cycle.
- **Automatic Seam Tracking:** Live 3D mating-edge extraction dynamically generates 9 seam-aligned targets (`Auto_Weld_P1..P9`), torch yaw correction, and gap-adaptive speed (`35–90 mm/s`).
- **Two-Stage Defect Simulation:** Stage 1 pre-weld geometric gates (Excessive Gap `> 8.0 mm`, Misalignment `> 6.0°`, Overlap) with `180 mm/s` red warning scan; Stage 2 mid-seam **Arc Interruption** fault (golden bead → red fault marker → cold gap).
- **Automated Quality Sorting:** OK assemblies routed to **Exit Conveyor 2** (rotated `90°`); DEFECT assemblies isolated onto the **Red Reject Table** via smooth elbow-up kinematics (**100% accuracy across 24 verified cycles, 0 missed plates, 0 collisions**).

## Project Files
- **RoboDK Station:** [`welding_project.rdk`](welding_project.rdk) *(all 8 Python scripts embedded; pre-reset)*
- **Project Report:** [`G14_Project_Report_Deniz_Yuksel.pdf`](G14_Project_Report_Deniz_Yuksel.pdf) | [`G14_Project_Report_Deniz_Yuksel.docx`](G14_Project_Report_Deniz_Yuksel.docx)
- **Project Presentation:** [`G14_Project_Presentation_Deniz_Yuksel.pptx`](G14_Project_Presentation_Deniz_Yuksel.pptx) *(embedded OK & Defect videos)*
- **Python Scripts:** [`scripts/`](scripts/) *(readable copies of all 8 embedded RoboDK scripts)*
- **Demo Videos:** [`Video 1 — OK Part (16s)`](media/G14_Video_1_OK_Part.mp4) | [`Video 2 — 3 Defect Modes (38s)`](media/G14_Video_2_Defect_Parts.mp4)

## Quick Start in RoboDK
1. Open [`welding_project.rdk`](welding_project.rdk) in **RoboDK** (with an active license).
2. Ensure **Check Collisions** on the top toolbar is turned **OFF** during simulation playback.
3. Double-click **`Reset_Cell`** to verify nominal start poses, then run **`Adaptive_Loop_Cell`** (continuous loop) or any single-cycle demo:
   - `Demo_1_PathCorrection_OK` (Normal OK → Exit Conveyor 2)
   - `Demo_2_Defect_ExcessiveGap` (Wide Gap > 8 mm → Red Reject Table)
   - `Demo_3_Defect_Misalignment` (Angle > 6° → Red Reject Table)
   - `Demo_4_Defect_ArcFault` (Mid-Seam Arc Drop → Red Reject Table)
