# Automated Multi-Robot Color Sorting and Packaging System

**MECE 574 Industrial Automation and Robotics Technology**

**Group 3, Fall 2026**

**Kaan Cem İrengün and Göktuğ Can**

## Requirements

- RoboDK with Python script execution available.
- Python 3.
- G3_Fall2026.rdk
- main.py
- environment.py

Keep the project files in the same local folder so the station can find its scripts.

## Run the 12-box Demonstration

1. Download the RoboDK station file and both Python scripts from this GitHub project folder.
2. Place all three files in the same local folder.
3. Open RoboDK. Use **File > Open** to open G3_Fall2026.rdk.
4. In the station tree, expand the **Run** folder.
5. Double-click **Reset_Cell** and wait for the reset to finish. The conveyors and packing cartons should be clear of any boxes from the previous run.
6. Double-click **Run_Demo** to start the demonstration.
7. Watch R1 sort the incoming boxes onto their color conveyors. R2 packs yellow boxes, R3 packs red boxes, and R4 packs green boxes.
8. At the end of the 12-box run, check the output area for three filled cartons. Each should contain four boxes of the matching color in a 2 × 2 arrangement.

To repeat the demonstration, wait for the current run to finish and start again at step 5.

## Run the Interlock Test

Run **Reset_Cell**, then double-click **Run_Interlock_Test** in the **Run** folder. Watch the yellow conveyor's loading position. R1 should hold the next transfer while that position is occupied and resume once it clears.

## Submission

Final term project submission for MECE574 - Fall 2026.
