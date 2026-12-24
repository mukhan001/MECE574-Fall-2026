# G10 — Dual-UR5 Gearbox Assembly and Optical Quality Inspection Cell in RoboDK

**Course:** MECE 574 — Industrial Automation and Robotics Technology (Fall 2026–2027)  
**Group:** G10 (`G10_Fall2026`)  
**Student:** Yağmur İrem GÖL (`22244410034`)

## Project Overview
This project presents the design and simulation of a collaborative **Dual-UR5 Gearbox Assembly and Optical Quality Inspection Cell** developed in **RoboDK**.

- **Feeding & Supply:** Empty gearbox housings arrive along a 1-axis `Conveyor-Belt-2m` conveyor. A 16-part gear supply bin (`Disli_Kutusu`, 4×4 grid) and an 8-cover magazine feed the assembly station.
- **Collaborative Assembly:** **Robot A (UR5)** picks two shaft-gears and places them into the housing, then adds the cover. **Robot B (UR5)** tightens the four corner bolts. Both robots jointly lift the assembled housing before Robot B transfers it to the inspection station.
- **Optical Quality Inspection & Sorting:** A laser height check and signal tower route clean assemblies (green signal) to the 4-capacity Accept Box and defective assemblies with a jammed gear / crooked cover (red signal) to the 4-capacity Reject Box.

## Main Simulation Programs (RoboDK)
All motions, part attach/detach actions, signal lights, and dual-robot synchronization run natively in RoboDK with **0 collisions and 0 warnings**:
- `Ana_Cevrim`: Runs two back-to-back assemblies in one cycle (1st accepted, 2nd rejected).
- `Ana_Tam_Kapasite`: Runs 4 consecutive cycles to fill both 4-capacity collection boxes (4/4).
- `Ana_Hata_Duzeltme`: Detects and reworks a tilted gear during intermediate inspection prior to cover placement.

## Repository Contents
- `G10_Fall2026.rdk` — Complete RoboDK simulation station file
- `G10_Fall2026_Project_Report.pdf` — Final project report (PDF)
- `G10_Fall2026_Project_Report.docx` — Final project report (Word)
- `G10_Fall2026_Presentation.pptx` — Project presentation slides
- `MECE574_Project_Proposal_YagmurIremGOL_22244410034 (1).docx` — Project proposal
